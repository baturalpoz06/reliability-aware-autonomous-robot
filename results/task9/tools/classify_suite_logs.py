import re,sys,glob,os,collections
ansi=re.compile(r'\x1b\[[0-9;]*m')
rows=[]
for f in sorted(glob.glob(sys.argv[1],recursive=True)):
    L=[ansi.sub('',l) for l in open(f,errors='replace')]
    s=''.join(L)
    i_int=next((i for i,l in enumerate(L) if 'user interrupted with ctrl-c' in l),None)
    gz_fin=[i for i,l in enumerate(L) if re.search(r'\[gz-\d+\]: process has (finished cleanly|died)',l)]
    gz_sig=[i for i,l in enumerate(L) if re.search(r"sending signal 'SIGINT' to process\[gz-\d+\]",l)]
    esc=[l.strip()[:90] for l in L if 'escalating to' in l]
    sigterm_ext='SIGTERM' in s and 'user interrupted' in s and 'signal_handler(SIGTERM)' in s
    if i_int is None: cls='no-sigint'
    elif gz_fin and gz_fin[0]<i_int: cls='gz-exited-before-SIGINT(service)'
    elif gz_sig and gz_fin: cls='gz-alive-at-SIGINT,exited-after'
    elif gz_sig and not gz_fin: cls='gz-SIGINT-sent,never-exited'
    elif not gz_sig and not gz_fin: cls='gz-NO-SIGINT-LOG,never-exited'
    else: cls='other'
    nproc=len(set(re.findall(r'\[INFO\] \[([\w-]+-\d+)\]: process started',s)))
    fin=len(set(re.findall(r'\[([\w-]+-\d+)\]: process has (?:finished cleanly|died)',s)))
    rows.append((cls,bool(esc),nproc,fin,f,esc[:2]))
c=collections.Counter((r[0],r[1]) for r in rows)
for k,v in sorted(c.items()): print(v,k)
for r in rows:
    if r[1] or r[0] not in ('gz-exited-before-SIGINT(service)',): print(r[0],'esc' if r[1] else '','procs %d fin %d'%(r[2],r[3]),r[4],r[5])
