"""Compare the schematic's exported netlist with design.py pin-by-pin."""
import re, subprocess, sys
from design import PARTS
subprocess.run(["kicad-cli","sch","export","netlist","--format","kicadsexpr","-o","/tmp/jm.net","JointModule.kicad_sch"],check=True,capture_output=True)
t=open("/tmp/jm.net").read()
sch={}
for m in re.finditer(r'\(net \(code "\d+"\) \(name "([^"]*)"\)(.*?)(?=\(net \(code|\Z)', t, re.S):
    for r,p in re.findall(r'\(node \(ref "([^"]+)"\) \(pin "([^"]+)"', m.group(2)):
        sch[(r,p)]=m.group(1).lstrip("/")
bad=[]
for p in PARTS:
    for pin,net in p["pins"].items():
        got=sch.get((p["ref"],pin))
        if net and got!=net: bad.append((p["ref"],pin,net,got))
        if not net and got and not got.startswith("unconnected"): bad.append((p["ref"],pin,None,got))
print("schematic pins:",len(sch),"mismatches:",len(bad)); [print(" ",b) for b in bad[:20]]
sys.exit(1 if bad else 0)
