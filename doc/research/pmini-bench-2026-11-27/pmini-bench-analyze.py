import json,sys,collections,statistics
sys.path.insert(0,"/app")
import teledec,tamp
rows=[json.loads(s) for s in open(sys.argv[1])];tabs={};ages=[];sizes=[];counts=collections.Counter();errors=[];points=0;rawtotal=0;tamptotal=0;pminitotal=0
for r in rows:
 p=bytes.fromhex(r["packet"]);cid=p[0];counts[cid]+=1;sizes.append(len(p));tab=tabs.setdefault(r["src_port"],{})
 try:
  lines=list(teledec.decode_payload(cid,p[1:],tab))
  for l in lines:
   ages.append(r["received_ms"]-int(l.rsplit(" ",1)[1]));points+=1
  if cid==2:
   raw=teledec.decode_packet(p[1:]);rawtotal+=len(raw);tamptotal+=len(tamp.compress(raw))+1;pminitotal+=len(p)
 except Exception as e:errors.append(str(e))
ages.sort()
print(json.dumps({"packets":len(rows),"codecs":dict(counts),"decoded_points":points,"errors":errors,"max_payload":max(sizes,default=0),"sample_age_ms":{"min":min(ages,default=None),"median":statistics.median(ages) if ages else None,"p99":ages[int(len(ages)*.99)] if ages else None,"max":max(ages,default=None),"over_2000":sum(a>2000 for a in ages)},"pmini_bytes":pminitotal,"same_packet_tamp_bytes":tamptotal,"raw_bytes":rawtotal,"pmini_vs_tamp_saving_pct":100*(1-pminitotal/tamptotal) if tamptotal else None},indent=2))
