"""Prepare this one reviewed migration from frozen inputs; no documents changed."""
from pathlib import Path
import collections, datetime, hashlib, json, re, subprocess

D=Path('docs/status/evidence/agent_contract_repair/20261117')
BASE=json.loads((D/'baseline.json').read_text())
FINDINGS=json.loads((D/'findings.json').read_text())['findings']
NOW=datetime.datetime.now().astimezone().isoformat(timespec='seconds')
STAMP=datetime.datetime.fromisoformat(NOW).strftime('%Y-%m-%d_%H%M')
IMPORT_ID='agent-contract-20261117'
REGISTRY=D/'imports.json'
by=collections.defaultdict(list)
for i,f in enumerate(FINDINGS,1):by[f['file']].append((i,f['issue']))
changes={};renames={};ledger=[];imports={};research={}

def sha(data):return hashlib.sha256(data).hexdigest()
def metadata(s):return dict(re.findall(r'^- ([a-z_]+): (.*)$',s.split('\n## ',1)[0],re.M))
def set_meta(s,k,v):
    pattern=rf'^- {re.escape(k)}: .*\n'
    # Only the header is writable, never a historical event block.
    prefix,sep,rest=s.partition('\n## ')
    if re.search(pattern,prefix+'\n',re.M):prefix=re.sub(pattern,f'- {k}: {v}\n',prefix+'\n',count=1,flags=re.M).rstrip('\n')
    else:
        title,resthead=prefix.split('\n',1);prefix=title+'\n\n'+f'- {k}: {v}\n'+resthead.lstrip('\n')
    return prefix+sep+rest

def excerpt(s):
    # Verbatim first nonempty content block; keep claims attributed to old note.
    body=re.split(r'^## .+\n',s,flags=re.M,maxsplit=1)
    body=body[1] if len(body)>1 else re.split(r'\n\n(?=[^-\n#])',s,maxsplit=1)[-1]
    paras=[p for p in body.strip().split('\n\n') if p.strip() and not p.startswith('#')]
    p=paras[0] if paras else 'Historical content remains below its original headings.'
    return '\n'.join('> '+line for line in p.splitlines())

def snapshot_source(p):
    dst=D/'sources'/p;dst.parent.mkdir(parents=True,exist_ok=True)
    data=p.read_bytes()
    if dst.exists():assert dst.read_bytes()==data
    else:dst.write_bytes(data)
    return str(dst)

threads=[]
for p in Path('docs/agents/discuss').glob('*.md'):
    if p.name in ['OPEN.md','README.md']:continue
    s=p.read_text();threads.append((p,metadata(s),s))

for old, findings in by.items():
    if old.endswith('/OPEN.md'):continue
    original=(D/'originals'/old).read_text();s=original;m=metadata(s);unknowns={};sources={};new=old
    if '/discuss/' in old:
        s=set_meta(s,'kind','question')
        s=set_meta(s,'dispatch_ready','no')
        sources['kind']='Original Post asks for reviews decisions; question is non-runnable. Original thread body retained.'
        changes[old]=(new,s,sources)
        continue
    role=Path(old).parent.name
    # Recover a legacy combined metadata line literally, not from current owner.
    combined=re.search(r'^- role: (\w+) / agent: (\S+) / model: (\S+) / cli: (\S+)$',s,re.M)
    if combined:
        for k,v in zip(['role','agent','model','cli'],combined.groups()):s=set_meta(s,k,v);sources[k]='Original combined metadata line (split into four fields).'
        m=metadata(s)
    if 'role' not in m:s=set_meta(s,'role',role);sources['role']='Original role-note directory; no author identity inferred.'
    # Only explicit note->thread identity or compatible lineage+base+generation
    # can recover lifecycle values. A newer generation is never a substitute.
    candidates=[]
    explicit=[]
    for p,tm,ts in threads:
        linked=str(p) in original or p.name in original
        lineage=m.get('parent') and tm.get('parent')==m['parent'] and tm.get('subtask')==m.get('subtask')
        if linked:explicit.append((p,tm,ts))
        if not lineage:continue
        if m.get('generation') and tm.get('generation')!=m['generation']:continue
        samebase=m.get('base_revision') and tm.get('revision') and (m['base_revision'].startswith(tm['revision']) or tm['revision'].startswith(m['base_revision']))
        if linked or samebase:candidates.append((p,tm,ts,linked))
    direct=[c[:3] for c in candidates if c[3]]
    selected=direct if direct else [c[:3] for c in candidates]
    matched=selected[0] if len(selected)==1 else None
    record={'git_history':subprocess.run(['git','log','-3','--format=%H %aI %s','--',old],capture_output=True,text=True).stdout.splitlines(),
            'explicit_threads':[str(c[0]) for c in explicit], 'compatible_threads':[str(c[0]) for c in candidates], 'selected_thread':str(matched[0]) if matched else None}
    # A single explicitly linked claimed work-item identifies the execution owner.
    # The imported note states this source; it does not change original authorship.
    identity_thread=explicit[0] if len(explicit)==1 else None
    for key,threadkey in [('agent','to_agent'),('model','to_model'),('cli',None)]:
        if key in metadata(s):continue
        value=None
        if identity_thread:
            p,tm,ts=identity_thread
            claims=re.findall(r'^## Claim -- ([^/]+)/([^ ]+) -- .* -- ([^/]+)/([^\n]+)$',ts,re.M)
            if len(claims)==1 and claims[0][0]==role:
                owner={'agent':claims[0][1],'cli':claims[0][2],'model':claims[0][3]}
                value=owner[key];sources[key]=snapshot_source(p)+'#Claim (execution owner; original note author not independently established)'
        if value is None:
            value='unknown';unknowns[key]='Original header/combined fields, explicit linked thread identities and available per-path Git history do not establish this field. Adjacent notes/current agent are not evidence.'
        s=set_meta(s,key,value)
    status=metadata(s).get('status')
    if status not in ['open','done']:
        if status in ['blocked','in_progress','superseded','cancelled']:
            s=set_meta(s,'historical_status',status);s=set_meta(s,'status','open')
            sources['status']=f'Original status {status!r}; mapped conservatively to open, original outcome retained. No task pass asserted.'
            if metadata(s).get('parent'):
                # Preserve prior blocked attempt timestamp separately: completion
                # of an attempt is not completion of the still-open task.
                previous=metadata(s).get('completed_at')
                if previous and previous!='n/a':s=set_meta(s,'historical_attempt_completed_at',previous)
                s=set_meta(s,'completed_at','n/a')
        else:
            s=set_meta(s,'status','open');s=set_meta(s,'historical_status','unknown')
            unknowns['historical_status']='No valid original role-note status; missing status cannot prove completion. Imported conservatively as open; original body claims remain attributed.'
        sources.setdefault('status','Unknown original status; conservative open, with historical_status unknown and explicit reason.')
    for key in ['base_revision','started_at','completed_at']:
        if not metadata(s).get('parent') or key in metadata(s):continue
        value=None
        if key=='completed_at' and metadata(s).get('status')=='open':
            value='n/a';sources[key]='FORMAT section 6: running/blocked role note uses completed_at: n/a; historical open state preserved.'
        elif matched:
            p,tm,ts=matched
            if key=='base_revision':value=tm.get('revision')
            else:
                event='Claim' if key=='started_at' else 'Result'
                blocks=re.findall(r'^## '+event+r' -- .*?\n(.*?)(?=^## |\Z)',ts,re.M|re.S)
                vals=[]
                for block in blocks:
                    val=re.search(r'^- '+key+r': (.+)$',block,re.M)
                    if val and (event!='Result' or re.search(r'^- outcome: pass$',block,re.M)):vals.append(val.group(1))
                if len(set(vals))==1:value=vals[0]
            if value:sources[key]=snapshot_source(p)+f'#{key} (explicit compatible task identity; not file/commit time)'
        if value is None:
            value='unknown';unknowns[key]='Original field absent; compatible task thread is missing, ambiguous or lacks a unique matching lifecycle event. Git/file times and filename HHMM do not establish lifecycle time/revision.'
        s=set_meta(s,key,value)
    for section in ['Summary','Pointers','Requirement','Result']:
        if section in ['Requirement','Result'] and not metadata(s).get('parent'):continue
        if re.search(r'^## '+section+r'$',s,re.M):continue
        if section=='Pointers':
            refs=[]
            for candidate in re.findall(r'(?:docs|scripts|src|tests|research)/[^\s`"<>，。；（）()\[\]]+',original):
                candidate=candidate.rstrip('.,;:');candidate=re.sub(r':\d+(?:,\d+)*$','',candidate)
                if Path(candidate).exists() and candidate not in refs:refs.append(candidate)
            refs=refs[:10] or [str(D/'originals'/old)]
            content='\n'.join(f'- `{p}`' for p in refs)
            sources[section]='Existing paths extracted from original body; frozen original used when no extant path is available.'
        elif section=='Requirement' and matched:
            p,tm,ts=matched
            post=re.split(r'^## Post -- .*\n',ts,maxsplit=1,flags=re.M)
            body=post[1].split('\n## ',1)[0].strip().split('\n\n')[0] if len(post)>1 else ''
            content=f'Historical task context: `{p}`. This is a provenance reference, not a new requirement.\n\n'+'\n'.join('> '+l for l in body.splitlines())
            sources[section]=snapshot_source(p)+'#Post'
        else:
            qualifier='Original note excerpt; retained as a historical claim, not a new task verdict.'
            if section=='Requirement':qualifier='Exact original requirement not recovered; not_evaluated. Original task/context excerpt follows; no requirement is reconstructed from an outcome.'
            content=qualifier+'\n\n'+excerpt(original)
            sources[section]='Verbatim original first content block, explicitly attributed; no new outcome. Missing original requirement remains not_evaluated.'
        s=s.rstrip()+f'\n\n## {section}\n\n'+content+'\n'
    if any('filename convention' in issue for _,issue in findings):
        basename=Path(old).name;origdate=basename[:10];slug=basename[11:-3]
        new=str(Path(old).with_name(f'{STAMP}_legacy-{origdate}-{slug}.md'))
        renames[old]=new;unknowns['historical_note_time']='Original filename has no HHMM; no explicit note-creation timestamp in original header or linked events. Lifecycle and Git commit times are not note-creation time. New filename records migration time only.'
        s=set_meta(s,'historical_note_time','unknown');sources['filename']=f'Migration timestamp {NOW}; original date/name retained in slug and registry.'
    if unknowns:
        s=set_meta(s,'historical_import',IMPORT_ID);s=set_meta(s,'migrated_at',NOW)
        s=s.rstrip()+'\n\n## Historical provenance\n\n'+f'Imported from `{old}`; original SHA-256 `{sha(original.encode())}`.\nMigration time is not the original work time. Registry: `{REGISTRY}`.\n\n'+'\n'.join(f'- `{key}`: unknown. {reason}' for key,reason in unknowns.items())+'\n'
        imports[new]={'original_path':old,'original_sha256':sha(original.encode()),'unknowns':unknowns,'migrated_at':NOW}
    research[old]=record
    changes[old]=(new,s,sources)

# Mailbox repair preserves every unaffected byte and removes only three stale
# reply rows whose authoritative threads are demonstrably done.
op='docs/agents/discuss/OPEN.md';mail=Path(op).read_text();newmail=mail;mailreasons={}
used={int(n) for n in re.findall(r'Q-20261016-(\d+)',mail)};newid=f'Q-20261016-{max(used,default=0)+1}'
newmail=newmail.replace('| Q-20261016-BC1 |',f'| {newid} |')
mailreasons['id']=f'Q-20261016-BC1 -> {newid}; unique numeric ID; task state unchanged.'
for qid in ['Q-20260929-13','Q-20260929-17','Q-20260929-18']:
    line=next(l for l in mail.splitlines() if f'| {qid} |' in l)
    cols=[c.strip() for c in line.strip('|').split('|')];p=Path('docs/agents/discuss')/cols[13]
    assert metadata(p.read_text()).get('status')=='done'
    mailreasons[qid]=snapshot_source(p)+'#status: done; remove stale reply projection only, not task history.'
    newmail=newmail.replace(line+'\n','')
changes[op]=(op,newmail,mailreasons)

# Update active authoring documents only. Never touch archived evidence or
# another agent's dirty document; a conflict must be explicitly resolved.
dirty={line[3:] for line in BASE['dirty_state'].splitlines()}
active_dirs=['docs/agents','docs/plans','docs/architecture','docs/status/reviews','docs/runbooks','.cursor/rules','.agents']
active=set()
for directory in active_dirs:
    active.update(str(p) for p in Path(directory).rglob('*.md'))
    active.update(str(p) for p in Path(directory).rglob('*.mdc'))
active.add('AGENTS.md')
# Original basename mentions (including relative links) and qualified paths.
for path in sorted(active|set(changes)):
    if path.startswith('docs/status/evidence/'):continue
    s=changes[path][1] if path in changes else Path(path).read_text()
    before=s
    for old,new in renames.items():
        # Preserve original_path provenance prose; replace only outside the
        # provenance section, which explicitly names the historical source.
        prefix,sep,tail=s.partition('\n## Historical provenance\n')
        def substitute(match):
            token_prefix=prefix[max(prefix.rfind(' ',0,match.start()),prefix.rfind('`',0,match.start()),prefix.rfind('\n',0,match.start()))+1:match.start()]
            if 'docs/status/evidence/' in token_prefix or 'docs/archive/' in token_prefix:
                return match.group(0)
            return new if match.group(0)==old else Path(new).name
        prefix=re.sub(re.escape(old)+'|'+re.escape(Path(old).name),substitute,prefix)
        s=prefix+sep+tail
    # Numeric ID references in active documents, not raw evidence.
    s=s.replace('Q-20261016-BC1',newid)
    if s!=before:
        if path in dirty:raise RuntimeError(f'concurrent dirty backlink needs review: {path}')
        if path in changes:changes[path]=(changes[path][0],s,changes[path][2])
        else:changes[path]=(path,s,{'backlinks':'Exact old/new path and mailbox-ID replacement; no historical evidence rewritten.'})

entries=[]
for old,(new,s,sources) in sorted(changes.items()):
    data=Path(old).read_bytes()
    if old!=op and old in by:assert data==(D/'originals'/old).read_bytes(),old
    if old not in by:
        dest=D/'originals'/old;dest.parent.mkdir(parents=True,exist_ok=True);dest.write_bytes(data)
    entries.append({'old_path':old,'new_path':new,'before_sha256':sha(data),'after_text':s,'sources':sources})
    for ident,issue in by.get(old,[]):
        ledger.append({'id':ident,'original_path':old,'path':new,'issue':issue,'status':'resolved','resolution':sources,'historical_unknowns':imports.get(new,{}).get('unknowns',{})})
assert len(ledger)==198
(D/'migration.json').write_text(json.dumps({'schema':'agent-document-migration-v1','id':IMPORT_ID,'entries':entries},ensure_ascii=False,indent=2)+'\n')
(D/'ledger.json').write_text(json.dumps(sorted(ledger,key=lambda x:x['id']),ensure_ascii=False,indent=2)+'\n')
(D/'recovery.json').write_text(json.dumps(research,ensure_ascii=False,indent=2)+'\n')
(REGISTRY).write_text(json.dumps({'schema':'agent-historical-imports-v1','id':IMPORT_ID,'baseline':'baseline.json','findings':'findings.json','notes':imports},ensure_ascii=False,indent=2)+'\n')
(D/'renames.json').write_text(json.dumps(renames,ensure_ascii=False,indent=2)+'\n')
(D/'.gitattributes').write_text('originals/** -diff\nsources/** -diff\n*.log -diff\n')
print(json.dumps({'documents':len(entries),'findings':len(ledger),'renames':len(renames),'imports':len(imports),'unknown_fields':sum(len(i['unknowns']) for i in imports.values())}))
