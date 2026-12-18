import time,struct,sys
exec(open('Arm/Sequence.py').read())
ids=[1,2,3,4,5,7]
limits=[(0,700)]+[(0,1000)]*5
select.select=lambda *a:([],[],[])
start=[525,200,143,654,740,556]
end=[500,215,15,700,875,500]
cfg=dict(name='factory_ready',points={},factory=[[1000]+end],start=start,expires=time.time()+10)
for speed,ms in [(200,675),(150,900),(100,1350),(70,1929),(50,2700)]:
 cfg['speed']=speed
 cfg['frames']=trajectory(cfg,start,limits)
 assert cfg['frames']==[[ms]+end]
 sent=[]
 assert sequence(cfg,start,limits,sent.append,lambda:end)==end
 assert len(sent)==1 and len(sent[0])==60
 for j,sid in enumerate(ids):
  p=sent[0][10*j:10*j+10]
  assert struct.unpack('<BBBHH',p[2:9])==(sid,7,1,end[j],ms) and sum(p[2:])%256==255
sent=[]
try:sequence(cfg,start,limits,sent.append,lambda:start)
except SystemExit as e:assert e.code==2 and len(sent)==1
else:assert False
cfg['frames'][0][1]+=1
try:sequence(cfg,start,limits,sent.append,lambda:end)
except ValueError:assert len(sent)==1
else:assert False
print('PASS')


