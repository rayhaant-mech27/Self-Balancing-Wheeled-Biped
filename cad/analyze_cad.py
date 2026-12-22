import xml.etree.ElementTree as ET,json,re
from pathlib import Path
import numpy as np
root=Path(__file__).resolve().parent.parent
r=ET.parse(root/'cad/Complete_Assembly.xml').getroot()
ns={'s':'urn:mathworks:SimscapeMultibody:import'}
def vec(e,path): return np.fromstring(e.find(path,ns).text,sep=' ')
parts={}
for p in r.findall('s:Parts/s:Part',ns):
 mp=p.find('s:MassProperties',ns); m=float(mp.find('s:Mass',ns).text); c=vec(mp,'s:CenterOfMass'); a=vec(mp,'s:Inertia')
 # XML sequence: Ixx Iyy Izz Iyz Izx Ixy. Simscape products are already
 # NEGATED integrals, i.e. signed off-diagonal tensor entries (no extra minus).
 I=np.diag(a[:3]);I[1,2]=I[2,1]=a[3];I[0,2]=I[2,0]=a[4];I[0,1]=I[1,0]=a[5]
 parts[p.attrib['uid']]={'mass':m,'com_local':c,'inertia_local':I,'file':p.find('s:GeometryFile',ns).attrib['name']}
items={}
for inst in r.findall('s:RootAssembly/s:InstanceTree/s:Instance',ns):
 p=parts[inst.attrib['entityUid']];R=vec(inst,'s:Transform/s:Rotation').reshape(3,3);t=vec(inst,'s:Transform/s:Translation')
 items[inst.attrib['name']]={**p,'R':R,'t':t,'com':R@p['com_local']+t,'inertia':R@p['inertia_local']@R.T}
def point(name,p):return items[name]['R']@np.array(p)+items[name]['t']
A=point('AD-1',[0,0,0]);D=point('AD-1',[.135,0,0]);B=point('CB-1',[0,0,0]);C=point('CB-1',[.148,0,0]);E=point('CD_DE-1',[.16,0,0])
def aggregate(names):
 mass=sum(items[k]['mass'] for k in names);com=sum(items[k]['mass']*items[k]['com'] for k in names)/mass
 I=sum(items[k]['inertia']+items[k]['mass']*((np.dot(items[k]['com']-com,items[k]['com']-com))*np.eye(3)-np.outer(items[k]['com']-com,items[k]['com']-com)) for k in names)
 return dict(mass=mass,com=com,inertia=I)
allprops=aggregate(list(items)); bodyprops=aggregate([k for k in items if not k.startswith('RC Wheel')]); mw=items['RC Wheel and Tire 80mm-1']['mass'];Jw=items['RC Wheel and Tire 80mm-1']['inertia'][2,2]
out=dict(items=items,total=allprops,body=bodyprops,points=dict(A=A,B=B,C=C,D=D,E=E),lengths=dict(AD=np.linalg.norm((D-A)[:2]),BC=np.linalg.norm((C-B)[:2]),CD=np.linalg.norm((C-D)[:2]),DE=np.linalg.norm((E-D)[:2]),Bx=B[0]-A[0],Bz=B[1]-A[1]),wheel_mass=mw,wheel_axial_inertia=Jw,track=abs(items['RC Wheel and Tire 80mm-1']['com'][2]-items['RC Wheel and Tire 80mm-2']['com'][2]),body_axle_offset=bodyprops['com'][:2]-E[:2])
step=(root/'cad/Chassis_Default_sldprt.STEP').read_text()
coords={int(i):np.fromstring(s,sep=',')/1000 for i,s in re.findall(r"#(\d+)\s*=\s*CARTESIAN_POINT\s*\([^,]*,\s*\(([^)]+)\)",step)}
refs=[int(i) for i in re.findall(r"VERTEX_POINT\s*\([^,]*,\s*#(\d+)\s*\)",step)]
vertices=np.array([point('Chassis-1',coords[i]) for i in refs])
out['chassis_vertex_bounds']={'min':vertices.min(axis=0),'max':vertices.max(axis=0)}
out['chassis_top_above_hip']=vertices[:,1].max()-A[1]
out['neutral_height_vertex_based']=vertices[:,1].max()-E[1]+.04
assert abs(allprops['mass']-3.55915)<1e-6
assert np.linalg.norm(allprops['com'])<1e-5
def default(o):return o.tolist() if isinstance(o,np.ndarray) else float(o)
(root/'cad/cad_parameters.json').write_text(json.dumps(out,indent=2,default=default))
print(json.dumps({k:v for k,v in out.items() if k!='items'},indent=2,default=default))
