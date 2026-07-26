import re,glob,os
files=["report.tex"]+sorted(glob.glob("tables_*.tex"))
ok=True
for f in files:
    s=open(f,encoding="utf-8").read()
    # strip comments lines? keep; % in our files should all be \%
    # brace balance on non-comment text: remove \% first
    t=s.replace("\\%","")
    # find bare % (comment starters) - list them
    bare_pct=[i+1 for i,line in enumerate(s.splitlines()) if "%" in line.replace("\\%","")]
    ob,cb=t.count("{"),t.count("}")
    # environment stack
    stack=[]; env_ok=True; errs=[]
    for m in re.finditer(r"\\(begin|end)\{([^}]+)\}",s):
        kind,env=m.group(1),m.group(2)
        if kind=="begin": stack.append((env,m.start()))
        else:
            if not stack or stack[-1][0]!=env:
                env_ok=False; errs.append((env,m.start()))
            else: stack.pop()
    # special char scans (outside simple heuristics)
    # bare & : count & ; acceptable inside tabular/longtable; report.tex has tabulars too
    # bare _ outside $ : find _ not preceded by \ and not inside $...$ (rough)
    problems=[]
    # check _ usage: list lines with _ ; we ensure they are within math by checking $ on line
    for ln,line in enumerate(s.splitlines(),1):
        # skip lines that are pure latex macros with _ in control? none
        for mm in re.finditer(r"(?<!\\)_",line):
            # is this _ inside a $...$ on this line? crude: count $ before position
            pos=mm.start()
            n_dol=line[:pos].count("$")
            if n_dol%2==0:  # outside math
                problems.append((ln,"bare _ outside math",line.strip()[:60]))
    # bare # 
    for ln,line in enumerate(s.splitlines(),1):
        if "#" in line and "\\#" not in line:
            # # allowed in macro defs? we have none with # in tables; check
            problems.append((ln,"bare #",line.strip()[:60]))
    print(f"=== {f}: braces {ob}/{cb} {'OK' if ob==cb else 'MISMATCH'}; envs {'OK' if env_ok and not stack else 'MISMATCH '+str([e[0] for e in errs]+[e[0] for e in stack])}; bare% lines={bare_pct}; problems={problems[:5]}")
    if ob!=cb or not env_ok or stack or problems: ok=False
# asset existence
for m in re.finditer(r"\\includegraphics(?:\[[^\]]*\])?\{([^}]+)\}",open("report.tex").read()):
    p=m.group(1); print("graphic:",p, "EXISTS" if os.path.exists(p) else "MISSING"); ok&=os.path.exists(p)
for m in re.finditer(r"\\input\{([^}]+)\}",open("report.tex").read()):
    p=m.group(1); print("input:",p, "EXISTS" if os.path.exists(p) else "MISSING"); ok&=os.path.exists(p)
print("\nALL GOOD" if ok else "\nPROBLEMS FOUND")
