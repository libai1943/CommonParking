"""Fail fast if the selected HSL installation cannot actually factorize."""
import worker
import hashlib
from pathlib import Path
import json

hsl=worker.load_solver()
ca=worker.ca
x=ca.SX.sym("x",2)
solver=ca.nlpsol("check","ipopt",{"x":x, "f":ca.sumsqr(x), "g":x[0]+x[1]},{
    "ipopt.option_file_name":"", "ipopt.linear_solver":"ma57", "ipopt.hsllib":hsl,
    "ipopt.print_level":5, "ipopt.tol":1e-10,"print_time":False})
ans=solver(lbg=2,ubg=2,x0=[0.,0.])
if not solver.stats()["success"] or float(ca.norm_inf(ans["x"]-1))>1.e-7:
    raise RuntimeError("IPOPT/MA57 validation failed.")
print(json.dumps({"casadi":ca.__version__,"linear_solver":"ma57","status":solver.stats()["return_status"],
                  "hsl_sha256":hashlib.sha256(Path(hsl).read_bytes()).hexdigest()}))
