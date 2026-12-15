import os,sys
from pathlib import Path
os.chdir(Path(__file__).parent)
import casadi as ca
xs=ca.SX.sym('x',11); v=ca.SX.sym('v',4); lam=ca.SX.sym('lambda',7)
a,b=xs[:5],xs[5:10]
h=xs[10]*v[0]
def model(q):
    return ca.vertcat(q[3]*ca.cos(q[2]),q[3]*ca.sin(q[2]),q[3]*ca.tan(q[4])/v[1])
f0,f1=model(a),model(b)
m=.5*(a+b)+ca.vertcat((f0-f1)*h/8,0,0)
ge=b[:3]-a[:3]-h/6*(f0+4*model(m)+f1)
d=b[3:]-a[3:]
g=ca.vertcat(ge,d-h*v[2:],-d-h*v[2:])
j=ca.jacobian(g,xs)
H=ca.tril(ca.hessian(ca.dot(lam,g),xs)[0])
C=ca.CodeGenerator('interval.c',{'with_header':True})
C.add(ca.Function('interval',[xs,v],[g]))
C.add(ca.Function('jac_interval',[xs,v],[j]))
C.add(ca.Function('hes_interval',[xs,v,lam],[H]))
C.generate()
with open('indices.h','w') as f:
    for name,obj in [('J',j),('H',H)]:
        rows,cols=obj.sparsity().get_triplet()
        f.write('#define N%s %d\n'%(name,len(rows)))
        for axis,data in [('r',rows),('c',cols)]:
            f.write('static const int %s%s[]={%s};\n'%(name,axis,','.join(map(str,data))))
