#!/usr/bin/env python3
"""Preserve pinned upstream sources and emit the six-axis FK/IK-only URDF."""
from pathlib import Path
import copy, hashlib, json, urllib.request, xml.etree.ElementTree as ET
OUT=Path(__file__).resolve().parent
COMMIT='45f4769d826cf3ac62a65495f2db67b78b0c81df'
BASE='https://raw.githubusercontent.com/ros-industrial/abb/'+COMMIT+'/abb_irb2400_support/'
FILES={'irb2400_12_155_macro.xacro':'urdf/irb2400_12_155_macro.xacro',
       'irb2400_12_155.xacro':'urdf/irb2400_12_155.xacro',
       'package.xml':'package.xml','LICENSE':'LICENSE'}
records=[]
for name,upstream in FILES.items():
    path=OUT/name
    if not path.exists(): path.write_bytes(urllib.request.urlopen(BASE+upstream,timeout=30).read())
    records.append({'path':name,'url':BASE+upstream,'sha256':hashlib.sha256(path.read_bytes()).hexdigest()})
root=ET.parse(OUT/'irb2400_12_155_macro.xacro').getroot()
macro=root.find('{http://ros.org/wiki/xacro}macro')
robot=ET.Element('robot',{'name':'abb_irb2400_12_155_kinematic'})
removed_branches={'link_lever_a','link_lever_b'}
limits=[]
for source in macro:
    if source.tag not in ('link','joint'): continue
    node=copy.deepcopy(source)
    for e in node.iter():
        for key,value in e.attrib.items(): e.set(key,value.replace('${prefix}',''))
    if node.tag=='link':
        if node.get('name') in removed_branches: continue
        for child in list(node):
            if child.tag in ('visual','collision'): node.remove(child)
    else:
        if node.find('mimic') is not None: continue
        if node.get('type')=='revolute':
            lim=node.find('limit')
            limits.append({'name':node.get('name'),'lower':float(lim.get('lower')),
                           'upper':float(lim.get('upper')),'velocity':float(lim.get('velocity')),
                           'effort':float(lim.get('effort'))})
    robot.append(node)
xml=ET.tostring(robot,encoding='unicode')
xml='\n'.join(line.rstrip() for line in xml.splitlines())
(OUT/'irb2400_12_155_kinematic.urdf').write_text('<?xml version="1.0"?>\n<!-- Derived from pinned ROS-Industrial Xacro. Visual/collision geometry and two auxiliary mimic lever branches removed; arm chain and tool0 transform preserved. FK/IK only: no inertial model. -->\n'+xml+'\n',encoding='utf-8')
meta={'model_id':'abb_irb2400_12_155','model_name':'ABB IRB 2400-12/1.55',
      'variant_notice':'This is the explicit ROS-Industrial 12/1.55 model, not a 10 kg or 16 kg variant.',
      'repository':'https://github.com/ros-industrial/abb','commit':COMMIT,'license':'Apache-2.0',
      'sources':records,'generated_urdf':'irb2400_12_155_kinematic.urdf',
      'scope':'Six-axis kinematics for tool0 only; no dynamics, collision geometry or hardware certification.',
      'modifications':['Expanded the prefix-empty Xacro macro without ROS/xacro runtime.',
                       'Removed visual and collision geometry (no mesh download needed).',
                       'Removed auxiliary joint_3 mimic lever branches to retain six independent arm DOFs; the base_link-to-tool0 chain is unchanged.'],
      'base_frame':'base_link','tcp_frame':'tool0','arm_joint_order':[x['name'] for x in limits],
      'joint_limits_from_upstream':limits,'acceleration_limits':None,'jerk_limits':None,
      'torque_limits':None,'upstream_effort_note':'All six effort entries are zero placeholders; no actuator torque limit is inferred.',
      'tcp_speed_limits':None,'tcp_acceleration_limits':None,
      'local_resources_checked':{'RobotModel':'Only UR10e CAD resources were found.',
          'ABB_Studio/Solution1':'MOC.cfg selects ROB1_120_0.58_3.',
          'ABB_Studio/Solution2':'MOC.cfg selects ROB1_1600_1.2_6.'}}
(OUT/'source.json').write_text(json.dumps(meta,indent=2,ensure_ascii=False)+'\n',encoding='utf-8')
print(json.dumps({'out':str(OUT),'joints':len(limits),'model':meta['model_name'],'files':list(FILES)+[meta['generated_urdf'],'source.json']}))
