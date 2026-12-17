"""Check contact, duration, distinct tube credit, release and reset."""
from control import Bench
t=Bench('CTC','insert_tubes').t
def grip(i,pads,z,n):
    t.links={frozenset((t.ids[i],pad)) for pad in pads}
    t.p[i,2]=z
    for _ in range(n):t.check_lift(i)
left,right=t.fingers
grip(0,left,50,10)
grip(0,[left[0],right[1]],70,10)
grip(0,left,70,4)
assert t.score==0
grip(0,left,70,1)
assert t.score==1
grip(0,[],50,10)
grip(0,right,80,10)
assert t.score==1
grip(1,right,70,5)
assert t.score==2
t.reset()
assert t.score==0
print('Lift credit OK')
