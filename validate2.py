import re,glob,os
MATH_ENVS=["equation","equation*","align","align*","alignat","alignat*","gather","gather*","multline","multline*","displaymath","eqnarray","eqnarray*"]
TAB_ENVS=["tabular","tabular*","tabularx","longtable","array"]
def strip_envs(s,names):
    for n in names:
        s=re.sub(r"\\begin\{"+re.escape(n)+r"\}.*?\\end\{"+re.escape(n)+r"\}","",s,flags=re.S)
    return s
def strip_math(s):
    s=re.sub(r"(?<!\\)%[^\n]*","",s)              # comments
    s=strip_envs(s,MATH_ENVS)
    s=re.sub(r"\\\[[\s\S]*?\\\]","",s)            # display math
    s=re.sub(r"\\\([\s\S]*?\\\)","",s)
    s=re.sub(r"\$[^$]*\$","",s)                   # inline math
    return s
files=["report.tex"]+sorted(glob.glob("t*.tex"))
allok=True
for f in files:
    s=open(f,encoding="utf-8").read()
    t=s.replace("\\%","")
    ob,cb=t.count("{"),t.count("}")
    # env balance on original (comments removed)
    sc=re.sub(r"(?<!\\)%[^\n]*","",s)
    stack=[]; eok=True; bad=[]
    for m in re.finditer(r"\\(begin|end)\{([^}]+)\}",sc):
        if m.group(1)=="begin": stack.append(m.group(2))
        else:
            if not stack or stack[-1]!=m.group(2): eok=False; bad.append(m.group(2))
            else: stack.pop()
    nm=strip_math(s)
    bare_under=[(i+1,l.strip()[:55]) for i,l in enumerate(nm.splitlines()) if re.search(r"(?<!\\)_",l)]
    nmt=strip_envs(nm,TAB_ENVS)
    bare_amp=[(i+1,l.strip()[:55]) for i,l in enumerate(nmt.splitlines()) if "&" in l]
    bare_hash=[(i+1,l.strip()[:55]) for i,l in enumerate(nm.splitlines()) if "#" in l and "\\#" not in l]
    status = (ob==cb) and eok and not stack and not bare_under and not bare_amp and not bare_hash
    allok&=status
    print(f"{f}: braces{'OK' if ob==cb else 'X'} envs{'OK' if eok and not stack else 'X'+str(bad+stack)} _{'OK' if not bare_under else bare_under[:2]} &{'OK' if not bare_amp else bare_amp[:2]} #{'OK' if not bare_hash else bare_hash[:2]}")
# assets
for m in re.finditer(r"\\includegraphics(?:\[[^\]]*\])?\{([^}]+)\}",open("report.tex").read()):
    allok&=os.path.exists(m.group(1))
for m in re.finditer(r"\\input\{([^}]+)\}",open("report.tex").read()):
    allok&=os.path.exists(m.group(1))
print("\n=== VALIDATION:", "PASS" if allok else "FAIL","===")
