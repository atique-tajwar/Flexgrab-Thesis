import csv, sys, re
rows=[]; ev=[]
for r in csv.reader(open(sys.argv[1], errors='ignore')):
    if len(r)<2: continue
    ts=r[0][11:23]; l=r[1]
    if l.startswith('L,'):
        p=l.split(',')
        try: rows.append(dict(ts=ts,t=float(p[1])/1000,st=p[2],mode=p[3],pulse=float(p[4]),mv=float(p[5]),F=float(p[6]),Fref=float(p[7]),v=float(p[8]),slip=float(p[9]),sq=float(p[10]),x=float(p[12]),y=float(p[13])))
        except: pass
    else: ev.append((ts,l))
# trials: from JAR note to next JAR note
jars=[i for i,(ts,l) in enumerate(ev) if 'NOTE JAR' in l]
def tsec(ts):
    h,m,s=ts.split(':'); return int(h)*3600+int(m)*60+float(s)
trials=[]
for k,i in enumerate(jars):
    j=jars[k+1] if k+1<len(jars) else len(ev)
    seg=ev[i:j]
    # last GRASP start in segment
    g=[n for n,(ts,l) in enumerate(seg) if 'GRASP start' in l]
    gs=seg[g[-1]]
    pours=[(ts,l) for ts,l in seg[g[-1]:] if 'NOTE +' in l]
    allpours=[(ts,l) for ts,l in seg if 'NOTE +' in l]
    end=[(ts,l) for ts,l in seg[g[-1]:] if 'DROPPED' in l or 'OPEN (command)' in l][0]
    slips=[ts for ts,l in seg[g[-1]:] if 'SLIP detected' in l]
    sett=[(ts,l) for ts,l in seg[g[-1]:] if 'SETTLED' in l]
    t0,t1=tsec(gs[0]),tsec(end[0])
    R=[r for r in rows if t0<=tsec(r['ts'])<=t1 and r['st'] in ('HOLD','SETTLED')]
    trials.append(dict(mode=R[0]['mode'],n=len(pours),nall=len(allpours),fail='DROPPED' in end[1],slips=slips,sett=sett,R=R,t0=t0,end=end,pours=pours,seg=seg))
for k,T in enumerate(trials):
    R=T['R']; mode=T['mode']
    first=[r for r in R if r['st']=='SETTLED'][:1]
    print(f"\n=== trial {k+1} mode {mode} pours={T['n']} (in segment {T['nall']}) {'FAIL' if T['fail'] else 'held'}  nominal load {32.25+T['n']*13.25:.1f} g")
    print("  settle F:", first[0]['F'] if first else None, " contact->settle pulses", R[0]['pulse'], first[0]['pulse'] if first else None)
    print("  settled events:", [ (ts,l.split('at ')[1][:6]) for ts,l in T['sett']])
    print("  slip events:", T['slips'])
    print(f"  max Fref {max(r['Fref'] for r in R):.2f}  max F {max(r['F'] for r in R):.2f}  max pulse {max(r['pulse'] for r in R):.1f}  final slip total {R[-1]['slip']:.2f} mm  pre-end slip {[r for r in R if r['F']>0][-1]['slip']:.2f}")
    # pours before first pour and time info
    if T['pours']: print("  first pour", T['pours'][0][0], "last pour", T['pours'][-1][0], " end", T['end'][0], T['end'][1][:30])
    # around each slip event: pulse/Fref/F before and 2.5 s after; slip mm in event
    for s in T['slips']:
        ts=tsec(s)
        before=[r for r in R if ts-0.3<=tsec(r['ts'])<ts]
        after=[r for r in R if ts<=tsec(r['ts'])<=ts+2.5]
        if not before or not after: continue
        b=before[-1]
        vmax=max(r['v'] for r in after)
        sl=after[-1]['slip']-b['slip']
        pmin=min(r['pulse'] for r in after); pmax=max(r['pulse'] for r in after)
        print(f"    slip@{s}: F {b['F']:.2f}->{after[-1]['F']:.2f} Fref {b['Fref']:.2f}->{max(r['Fref'] for r in after):.2f} pulse {b['pulse']:.1f}->[{pmin:.1f},{pmax:.1f}] slip {sl:.2f} mm vmax {vmax:.1f} mm/s sq_before {b['sq']:.0f}")
