exec(open('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts/integration_common.py',encoding='utf-8').read())
try:
 entries=[];new=[];cables=[];chain=[];features=[]
 for o in root.allOccurrences:
  name=o.fullPathName;top=name.split('+')[0]
  if top.startswith('15_') or '升起_h300' in name:continue
  attr=o.component.attributes.itemByName('PickerIntegration','role');role=attr.value if attr else 'original'
  if role in ['fastener','soft','reservation','reference_pose'] or top.startswith('08_'):continue
  for b in o.component.bRepBodies:
   if not b.isLightBulbOn:continue
   q=moved(b,o.transform2);e={'name':name+'/'+b.name,'body':q,'bbox':bounds(q),'role':role}
   if role=='cable':cables.append(e)
   elif role=='chain':chain.append(e)
   else:
    entries.append(e)
    if role in ['structure','battery','board','envelope','chain_anchor']:new.append(e)
 def bb_overlap(a,b):return all(a['bbox'][0][i]<b['bbox'][1][i] and a['bbox'][1][i]>b['bbox'][0][i] for i in range(3))
 rigid_issues=[];rigid_pairs=0;errors=[];checked=set()
 for a in new:
  for b in entries:
   if a is b or not bb_overlap(a,b):continue
   key=tuple(sorted([a['name'],b['name']]))
   if key in checked:continue
   checked.add(key);rigid_pairs+=1
   try:
    volume=intersection_volume(a['body'],b['body'])
    if volume>.01:rigid_issues.append({'a':a['name'],'b':b['name'],'volume_mm3':volume})
   except:errors.append({'a':a['name'],'b':b['name'],'error':traceback.format_exc()})
 cable_issues=[];cable_pairs=0
 for a in cables:
  for b in entries:
   if not bb_overlap(a,b):continue
   # This check is diagnostic: ports and compliant strain relief are not exact manufacturer models.
   cable_pairs+=1
   try:
    volume=intersection_volume(a['body'],b['body'])
    if volume>.1:cable_issues.append({'a':a['name'],'b':b['name'],'volume_mm3':volume})
   except:errors.append({'a':a['name'],'b':b['name'],'error':traceback.format_exc()})
 chain_issues=[];chain_pairs=0
 for a in chain:
  for b in entries:
   if b['role']=='chain_anchor' or not bb_overlap(a,b):continue
   chain_pairs+=1
   try:
    volume=intersection_volume(a['body'],b['body'])
    if volume>.01:chain_issues.append({'a':a['name'],'b':b['name'],'volume_mm3':volume})
   except:errors.append({'a':a['name'],'b':b['name'],'error':traceback.format_exc()})
 # Feature health is checked once per native component definition.
 seen=set()
 for c in [root]+[o.component for o in root.allOccurrences]:
  if c.entityToken in seen:continue
  seen.add(c.entityToken)
  for f in c.features:
   if f.healthState!=adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState:features.append({'component':c.name,'feature':f.name,'message':f.errorOrWarningMessage})
 result={'status':'pass' if not rigid_issues and not chain_issues and not errors and not features else 'needs_refinement','threshold_mm3':.01,'counts':{'new_rigid_bodies':len(new),'mating_and_original_bodies':len(entries),'rigid_candidate_pairs':rigid_pairs,'chain_bodies':len(chain),'chain_candidate_pairs':chain_pairs,'cable_envelope_bodies':len(cables),'cable_candidate_pairs':cable_pairs},'rigid_intersections':rigid_issues,'chain_intersections':chain_issues,'cable_route_diagnostics':cable_issues,'errors':errors,'feature_health_issues':features,'excluded':['Original source internal collisions','Simplified fastener/thread engagement','Soft pads and straps','Unselected equipment reservation envelopes','Hidden raised-endpoint pose','Chain end-to-mount intended overlap','Whole arm workspace, optical field of view, cable flex lifetime, strength and electrical compatibility'],'cable_diagnostics_scope':'Route envelopes, not physical connector or minimum-bend certification; reported crossings require local routing refinement'}
 save_json('integration_verification.json',result);note('INTEGRATION_VERIFICATION_'+result['status'].upper()+' rigid='+str(len(rigid_issues))+' chain='+str(len(chain_issues))+' cable='+str(len(cable_issues)))
except:
 note(traceback.format_exc());save_json('verification_error.json',{'error':traceback.format_exc()})
