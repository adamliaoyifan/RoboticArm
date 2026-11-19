import json,xml.etree.ElementTree as ET
from pathlib import Path
root=Path(__file__).parent
ids=json.loads((root/'collected_ids.json').read_text())
expected={}
for identity in ids:
    file,rest=identity.split('.py::',1)
    parts=rest.split('::')
    expected[(file.replace('/','.')+(':'+':'.join(parts[:-1]) if len(parts)>1 else '').replace('::','.').replace(':','.'),parts[-1])]=identity
elements=list(ET.parse(root/'execute.xml').getroot().iter('testcase'))
executed=[expected.get((element.attrib['classname'],element.attrib['name']), 'UNMATCHED:'+str(element.attrib)) for element in elements]
bad=[e.attrib for e in elements if any(c.tag in ('failure','error','skipped') for c in e)]
summary=dict(collected=len(ids),executed=len(executed),bad=bad,missing=sorted(set(ids)-set(executed)),extra=sorted(set(executed)-set(ids)),duplicate_execution=len(executed)-len(set(executed)))
summary['complete']=not bad and not summary['duplicate_execution'] and set(ids)==set(executed)
(root/'executed_ids_normalized.json').write_text(json.dumps(executed,indent=2)+'\n')
(root/'identity_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
print(summary)
raise SystemExit(0 if summary['complete'] else 1)
