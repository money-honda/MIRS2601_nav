import csv,json,math,statistics as s,collections
rec={z['t']:z['ranges'] for z in map(json.loads,open('logs/lidar-pair-receive.jsonl'))}
raw=collections.defaultdict(list)
for t,a,q in csv.reader(open('logs/lidar-pair-raw.csv')):
 if int(t) in rec:raw[int(t)].append((float(a),int(q)))
rfront=collections.defaultdict(list);pfront=collections.defaultdict(list)
n=0;bad=0;missing=0;mx=0
sets={t:{q for a,q in v} for t,v in raw.items()}
for t,i,q,p,a in csv.reader(open('logs/lidar-pair-publish.csv')):
 t=int(t);i=int(i);q=int(q);p=float(p);a=float(a)
 if t not in rec:continue
 if q:
  n+=1;delta=abs(rec[t][i]-q/4000);mx=max(mx,delta);bad+=delta>1e-6;missing+=q not in sets[t]
  if abs((math.degrees(a)+180)%360-180)>179:pfront[t].append(rec[t][i]*100)
for t,v in raw.items():
 rfront[t]=[q/40 for a,q in v if q and (a<1 or a>359)]
paired=[(s.median(rfront[t]),s.median(pfront[t])) for t in rec if rfront[t] and pfront[t]]
print('received_scans',len(rec),'points',n,'conversion_mismatch',bad,'max_error_m',mx,'not_in_raw',missing)
print('paired_front_scans',len(paired),'raw_cm',s.median(x[0] for x in paired),'ros_cm',s.median(x[1] for x in paired),'median_difference_cm',s.median(x[1]-x[0] for x in paired))
