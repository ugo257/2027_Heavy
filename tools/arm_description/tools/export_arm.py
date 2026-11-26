"""Export the saved arm geometry as a portable, fixed-base 7R URDF.

The gripper opening and actuator internal motion are locked in this first model.
All mass values are CAD values, not measured hardware identification.
"""
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent/'_deps'))
import csv,hashlib,json,re,xml.etree.ElementTree as E
import numpy as np
import trimesh
from scipy.spatial.transform import Rotation
from cad_io import streams,streams_bytes,display_mesh
from inspect_source import SOURCE,OUT,NS,massprop
DEFINITION=json.loads((OUT/'model_definition.json').read_text(encoding='utf-8'))

def fmt(v):return ' '.join(f'{float(x):.16g}' for x in np.ravel(v))
def origin(e,T):E.SubElement(e,'origin',xyz=fmt(T[:3,3]),rpy=fmt(Rotation.from_matrix(T[:3,:3]).as_euler('xyz')))
def trans(p):
    t=np.eye(4);t[:3,3]=p;return t
def shift(p):return np.dot(p,p)*np.eye(3)-np.outer(p,p)
def sw_tensor(raw):
    # SolidWorks returns positive products of inertia. Tensor cross terms
    # are their negatives (checked against full assembly aggregation).
    a=np.array(raw).reshape(3,3)
    return 2*np.diag(np.diag(a))-a
def write_xml(e,path):
    E.indent(e,space='  ');E.ElementTree(e).write(path,encoding='utf-8',xml_declaration=True)

def cached_meshes(data):
    b=data['FaceTessellations/Directory'];entries=[]
    for h in re.finditer(b'\xff\xfe\xff',b):
        p=h.start()+3;n=b[p];end=p+1+2*n
        entries.append((b[p+1:end].decode('utf-16le','replace'),end))
    records=[]
    for i,(name,end) in enumerate(entries[:-1]):
        if '@' not in name or not entries[i+1][0].startswith('000-'):continue
        chunk='FaceTessellations/'+entries[i+1][0];stamp=b[end+20:end+28];off=data[chunk].find(stamp)-4
        if off>=0:records.append((name,chunk,off))
    result={}
    for name,chunk,off in records:
        following=[o for _,c,o in records if c==chunk and o>off];end=min(following) if following else len(data[chunk])
        # The final segment identifies the leaf model; multiple instances reuse it.
        leaf=name.split('/')[-1].split('@')[0];model=re.sub(r'-\d+$','',leaf)
        mesh=display_mesh(data[chunk][off:end])
        result.setdefault(model,[]).append(mesh)
    return {n:trimesh.util.concatenate(ms) for n,ms in result.items()}

def main():
    from cad_paths import ASSEMBLY_PATH
    ref=OUT/'tools/cad_reference';cap=json.loads((ref/'assembly_mates.json').read_text(encoding='utf-8'))
    manifest=json.loads((ref/'source_manifest.json').read_text(encoding='utf-8'))
    for name,h in manifest.items():
        if hashlib.sha256((ASSEMBLY_PATH.parent/name).read_bytes()).hexdigest()!=h:raise ValueError('CAD changed: '+name)
    assert cap['source_sha256']==DEFINITION['source_sha256']==hashlib.sha256(ASSEMBLY_PATH.read_bytes()).hexdigest()
    assert cap['read_only'] and not cap['save_flag']
    data=streams(ASSEMBLY_PATH);xml=E.fromstring(data['swXmlContents/COMPINSTANCETREE'])
    models={x.attrib['id']:x for x in xml.find('s:swModelList',NS)}
    # Pack-and-Go renamed all swModelList swName fields alike. File reference,
    # not display name, identifies the actual top-level assembly.
    files={x.attrib['id']:x.attrib for x in xml.findall('.//s:swFile',NS)}
    top=next(m for m in models.values() if Path(files[m.attrib['swFileRef']]['swPath']).name==ASSEMBLY_PATH.name)
    refs=[r.attrib for r in top.findall('s:swReference',NS) if r.attrib.get('swSuppressed')=='NO']
    def key(s):return re.sub(r'^11\.\d+(?:-整车|整车)-','',s).replace('-11.3','')
    def Tof(r):return np.array([float(x) for x in r['swTransform'].split()]).reshape(4,4).T
    capture={key(c['name']):c for c in cap['components'] if not c['suppressed']}
    def current(r):return capture[key(r['swName']+'-'+r['swReferenceNumber'])]
    transform_error=0.
    for r in refs:
        x=current(r)['transform'];native=np.eye(4)
        native[:3,:3]=np.array(x[:9]).reshape(3,3).T;native[:3,3]=x[9:12]
        transform_error=max(transform_error,float(abs(native-Tof(r)).max()))
    assert transform_error<1e-8,('Cached and native assembly transforms differ',transform_error)
    def find(k):return next(r for r in refs if k in r['swName'])
    jr=[find(k) for k in ['j1-大臂过线法兰轴.SLDASM','j2-法兰轴.SLDASM','j3-法兰输出轴.SLDASM','j6-法兰轴1.SLDASM','dm_6220','j6-安装轴.SLDASM']]
    poses=[Tof(r) for r in jr];points=[t[:3,3].copy() for t in poses];axes=[t[:3,i].copy() for t,i in zip(poses,[0,0,0,2,1,2])]
    for i in [0,1,3]:axes[i]*=np.sign(axes[i][1])
    axes=[a/np.linalg.norm(a) for a in axes];points[0][1]=points[2][1]
    points.insert(0,np.array(DEFINITION['yaw']['point_in_base_m']));axes.insert(0,np.array(DEFINITION['yaw']['axis_in_base_at_zero']))
    frames=[np.eye(4)]+[trans(p) for p in points];F=poses[-1]
    print('Reading assembly-context display meshes...',flush=True);meshes=cached_meshes(data)
    def flatten(mid,T,path):
        children=models[mid].findall('s:swReference',NS)
        if not children:return [(path,T)]
        out=[]
        for c in children:
            a=c.attrib
            if a.get('swSuppressed')=='NO':out+=flatten(a['swModelRef'],T@Tof(a),a['swName'])
        return out
    groups=[[] for _ in range(8)];records=[]
    for r in refs:
        c=current(r);name=c['name'];g=DEFINITION['body_overrides'][name]['link'];T=Tof(r);local=[]
        for leaf,pose in flatten(r['swModelRef'],T,r['swName']):
            mesh=meshes.get(leaf)
            if mesh is None:raise ValueError('Missing assembly-context mesh '+leaf)
            mesh=mesh.copy();mesh.apply_transform(np.linalg.inv(frames[g])@pose);local.append(mesh)
        mass=c['mass'];center=np.array(c['center']);I=sw_tensor(c['inertia_com'])
        world_c=T[:3,:3]@center+T[:3,3];world_I=T[:3,:3]@I@T[:3,:3].T
        assert mass>0 and np.linalg.eigvalsh(I).min()>0,name
        groups[g].append((trimesh.util.concatenate(local),mass,world_c-frames[g][:3,3],world_I))
        records.append({'component':name,'rigid_link':g,'assignment':'; '.join(DEFINITION['body_overrides'][name]['evidence']),
          'mass_kg':mass,'mass_source':'11.25 SolidWorks read-only current component mass properties','com_component_m':center.tolist(),
          'inertia_component_kg_m2':I.tolist(),'T_B_component_zero':T.tolist(),'source_model':r['swName'],'visual_leaf_count':len(local)})
    root=E.Element('robot',name='heavy_arm_7r_locked_gripper')
    root.append(E.Comment('Seven pose joints joint_0..joint_6. Gripper fixed. Yaw motor absent from CAD; no invented inertial parameters.'))
    mj=E.SubElement(root,'mujoco');E.SubElement(mj,'compiler',discardvisual='false',fusestatic='false',strippath='false',inertiafromgeom='false')
    (OUT/'meshes').mkdir(exist_ok=True);links=[]
    for i,items in enumerate(groups):
        name='base_link' if i==0 else f'link_{i}';link=E.SubElement(root,'link',name=name)
        geom=trimesh.util.concatenate([x[0] for x in items]);original=len(geom.faces)
        # MuJoCo STL limit: simplify display geometry only. Inertias remain CAD values.
        if len(geom.faces)>100000:geom=geom.simplify_quadric_decimation(face_count=100000)
        geom.export(OUT/'meshes'/f'{name}.stl')
        total=sum(x[1] for x in items);c=sum(x[1]*x[2] for x in items)/total;I=sum(x[3]+x[1]*shift(x[2]-c) for x in items)
        ine=E.SubElement(link,'inertial');origin(ine,trans(c));E.SubElement(ine,'mass',value=f'{total:.16g}')
        E.SubElement(ine,'inertia',ixx=f'{I[0,0]:.16g}',iyy=f'{I[1,1]:.16g}',izz=f'{I[2,2]:.16g}',ixy=f'{I[0,1]:.16g}',ixz=f'{I[0,2]:.16g}',iyz=f'{I[1,2]:.16g}')
        vis=E.SubElement(link,'visual');E.SubElement(E.SubElement(vis,'geometry'),'mesh',filename=f'meshes/{name}.stl')
        E.SubElement(E.SubElement(vis,'material',name='color_'+name),'color',rgba='0.4 0.48 0.58 1')
        col=E.SubElement(link,'collision');origin(col,trans(geom.bounds.mean(axis=0)));E.SubElement(E.SubElement(col,'geometry'),'box',size=fmt(np.diff(geom.bounds,axis=0)[0]))
        links.append({'name':name,'mass_kg':total,'com_m':c.tolist(),'inertia_com_kg_m2':I.tolist(),'triangles':len(geom.faces),'source_triangles':original,'CAD_component_count':len(items),'T_B_link_zero':frames[i].tolist()})
    labels=['base_yaw','shoulder_pitch','elbow_pitch','forearm_roll','wrist_pitch','wrist_yaw','tool_roll'];motors=['DM4340','DM6248P','DM4340','DM4310','DM4310','DM6220','DM3507'];joints=[]
    for i in range(7):
        j=E.SubElement(root,'joint',name=f'joint_{i}',type='continuous');E.SubElement(j,'parent',link=links[i]['name']);E.SubElement(j,'child',link=links[i+1]['name']);origin(j,np.linalg.inv(frames[i])@frames[i+1]);E.SubElement(j,'axis',xyz=fmt(axes[i]))
        joints.append({'name':f'joint_{i}','label':labels[i],'point_in_base_m':points[i].tolist(),'axis_in_base_at_zero':axes[i].tolist(),'motor':motors[i],
          'hardware_position_limits_rad':None,'hardware_velocity_limit_rad_s':None,'hardware_torque_limit_Nm':None,'motor_to_joint_ratio':None})
    for name,parent,T in [('tool_mount','link_7',np.linalg.inv(frames[7])@F),('tcp','tool_mount',np.array(DEFINITION['tcp']['T_tool_mount_tcp']))]:
        E.SubElement(root,'link',name=name);j=E.SubElement(root,'joint',name=name+'_fixed',type='fixed');E.SubElement(j,'parent',link=parent);E.SubElement(j,'child',link=name);origin(j,T)
    write_xml(root,OUT/'heavy_arm.urdf')
    total=sum(l['mass_kg'] for l in links);com=sum(l['mass_kg']*(np.array(l['com_m'])+frames[i][:3,3]) for i,l in enumerate(links))/total
    inertia=sum(np.array(l['inertia_com_kg_m2'])+l['mass_kg']*shift(np.array(l['com_m'])+frames[i][:3,3]-com) for i,l in enumerate(links))
    errm=abs(total-cap['mass']);errc=float(np.linalg.norm(com-cap['center']));errI=float(abs(inertia-sw_tensor(cap['inertia_com'])).max())
    assert max(errm,errc)<1e-8,(errm,errc)
    # The current SW whole-assembly tensor differs slightly from the sum of
    # current per-component tensors. Preserve both and expose the residual;
    # do not scale component inertias to force a cosmetic match.
    assert errI<1e-5,('large CAD inertia discrepancy',errI)
    cfg={'source':str(ASSEMBLY_PATH),'source_sha256':cap['source_sha256'],'model_revision':DEFINITION['revision'],'joint_count':7,
       'model_scope':'7 pose revolute joints; locked gripper; fixed yaw-bearing support; missing yaw motor not synthesized',
       'source_mass_kg':cap['mass'],'export_mass_kg':total,'source_com_m':cap['center'],'source_inertia_com_kg_m2':sw_tensor(cap['inertia_com']).tolist(),
       'export_com_m':com.tolist(),'export_inertia_com_kg_m2':inertia.tolist(),'cad_mass_conservation_error_kg':errm,'cad_com_conservation_error_m':errc,'cad_inertia_conservation_error_kg_m2':errI,
       'joint_order':[j['name'] for j in joints],'joints':joints,'links':links,'components':records,'T_B_tool_zero':F.tolist(),'T_tool_mount_tcp':DEFINITION['tcp']['T_tool_mount_tcp'],
       'floor_z_m':DEFINITION['floor_z_m'],'base_frame':'11.25 CAD world; +Z up','zero':'11.25 saved pose','body_override_count':len(records),
       'native_vs_cached_component_transform_max_error':transform_error,
       'gripper':'eighth DM3507 independent; opening locked in this pose model','missing_components':DEFINITION['missing_components'],'hardware_calibrated':False,
       'CAD_mass_validity':'current SW recomputation; physical materials and missing drive inertia require verification'}
    (OUT/'model_config.json').write_text(json.dumps(cfg,ensure_ascii=False,indent=2),encoding='utf-8')
    with (OUT/'components.csv').open('w',encoding='utf-8-sig',newline='') as f:
        w=csv.writer(f);w.writerow(['component','rigid_link','mass_kg','assignment','mass_source'])
        for r in records:w.writerow([r[k] for k in ['component','rigid_link','mass_kg','assignment','mass_source']])
    print('EXPORTED',len(records),'components, 7 pose axes, CAD mass',total,'conservation',errm,errc,errI,flush=True)
if __name__=='__main__':main()
