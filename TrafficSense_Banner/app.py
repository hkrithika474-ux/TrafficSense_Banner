# TrafficSense - Domain-Specific Compiler for Adaptive Traffic Signal Control
# Single-file Flask app:  pip install flask   ->   python app.py   ->   http://127.0.0.1:5000
import operator
import re

from flask import Flask, render_template_string, request

app = Flask(__name__)

# =====================================================================
#  COMPILER  (Lexer -> Parser -> Semantic -> TAC -> Simulation)
# =====================================================================
class CompileError(Exception):
    def __init__(self, kind, msg):
        self.kind, self.msg = kind, msg


KEYWORDS = {"road", "if", "then", "else", "green", "yellow", "red"}
RELOPS = {">", "<", ">=", "<=", "==", "!="}
OPS = {">": operator.gt, "<": operator.lt, ">=": operator.ge,
       "<=": operator.le, "==": operator.eq, "!=": operator.ne}
TOKEN = re.compile(r"\s*(?:(\d+)|([A-Za-z_]\w*)|(>=|<=|==|!=|[><=;(),-]))")


# ---------- 1. Lexer ----------
def tokenize(src):
    toks, pos, src = [], 0, src.rstrip()
    while pos < len(src):
        m = TOKEN.match(src, pos)
        if not m:
            raise CompileError("Lexical error", f"Illegal character '{src[pos:].lstrip()[0]}'")
        num, word, op = m.groups()
        if num:
            toks.append(("num", num))
        elif word:
            toks.append(("kw" if word in KEYWORDS else "id", word))
        else:
            toks.append(("op", op))
        pos = m.end()
    return toks


# ---------- 2. Parser (recursive descent) ----------
def parse(toks):
    pos = 0

    def peek():
        return toks[pos] if pos < len(toks) else ("eof", "")

    def take(kind=None, text=None, what=""):
        nonlocal pos
        k, t = peek()
        if (kind and k != kind) or (text and t != text):
            if text == ";":
                raise CompileError("Syntax error", f"Missing ';' after '{toks[pos - 1][1]}'")
            raise CompileError("Syntax error",
                               f"Expected {what or text or kind} but found '{t or 'end of file'}'")
        pos += 1
        return t

    def number():
        neg = peek() == ("op", "-")
        if neg:
            take()
        v = int(take("num", what="a number"))
        return -v if neg else v

    def operand():
        if peek()[0] == "id":
            return ("id", take())
        return ("num", number())

    def branch():
        if peek()[0] == "kw" and peek()[1] in ("if", "green", "yellow", "red"):
            return statement()
        raise CompileError("Syntax error",
                           f"Expected green/yellow/red but found '{peek()[1] or 'end of file'}'")

    def statement():
        k, t = peek()
        if k == "kw" and t == "road":
            take()
            name = take("id", what="a road name")
            take("op", "=")
            v = number()
            take("op", ";")
            return ("road", name, v)
        if k == "kw" and t == "if":
            take()
            a = operand()
            op = take("op", what="a comparison operator")
            if op not in RELOPS:
                raise CompileError("Syntax error", f"'{op}' is not a comparison operator")
            b = operand()
            take("kw", "then", "'then'")
            then = branch()
            other = None
            if peek() == ("kw", "else"):
                take()
                other = branch()
            return ("if", a, op, b, then, other)
        if k == "kw" and t in ("green", "yellow", "red"):
            take()
            take("op", "(")
            road = take("id", what="a road name")
            take("op", ",")
            d = number()
            take("op", ")")
            take("op", ";")
            return ("signal", t, road, d)
        raise CompileError("Syntax error", f"Unexpected '{t or 'end of file'}'")

    if not toks:
        raise CompileError("Syntax error", "The program is empty")
    prog = []
    while pos < len(toks):
        prog.append(statement())
    return prog


# ---------- 3. Semantic analysis + symbol table ----------
def analyze(prog):
    roads = {}

    def check(n):
        if n[0] == "road":
            if n[1] in roads:
                raise CompileError("Validation error", f"Road '{n[1]}' is already declared")
            if n[2] < 0:
                raise CompileError("Validation error", f"Road '{n[1]}' has a negative value ({n[2]})")
            roads[n[1]] = n[2]
        elif n[0] == "if":
            for o in (n[1], n[3]):
                if o[0] == "id" and o[1] not in roads:
                    raise CompileError("Validation error", f"Road '{o[1]}' is not declared")
            check(n[4])
            if n[5]:
                check(n[5])
        else:  # signal
            if n[2] not in roads:
                raise CompileError("Validation error", f"Road '{n[2]}' is not declared")
            if n[3] <= 0:
                raise CompileError("Validation error", "Signal duration must be greater than 0")

    for s in prog:
        check(s)
    if not roads or all(v == 0 for v in roads.values()):
        raise CompileError("Invalid input", "All roads have 0 cars - no signal can be decided")
    return roads


# ---------- 4. Three-Address Code ----------
def gen_tac(prog):
    code, labels, count = [], set(), [0]

    def label(base):
        name, n = base, 2
        while name in labels:
            name, n = f"{base}{n}", n + 1
        labels.add(name)
        return name

    def opnd(o):
        return o[1] if o[0] == "id" else str(o[1])

    def gen(n):
        if n[0] == "road":
            code.append(("=", n[1], str(n[2])))
        elif n[0] == "signal":
            code.append(("sig", n[1], n[2], str(n[3])))
        else:
            _, a, op, b, then, other = n
            count[0] += 1
            t = f"t{count[0]}"
            code.append(("cmp", t, opnd(a), op, opnd(b)))
            lt = label(f"L_{then[2]}" if then[0] == "signal" else "L_then")
            le = label("L_end")
            code.append(("iftrue", t, lt))
            if other:
                gen(other)
            code.append(("goto", le))
            code.append(("label", lt))
            gen(then)
            code.append(("label", le))

    for s in prog:
        gen(s)
    return code


def fmt(i):
    if i[0] == "=":
        return f"{i[1]} = {i[2]}"
    if i[0] == "cmp":
        return f"{i[1]} = {i[2]} {i[3]} {i[4]}"
    if i[0] == "iftrue":
        return f"if {i[1]} goto {i[2]}"
    if i[0] == "goto":
        return f"goto {i[1]}"
    if i[0] == "label":
        return f"{i[1]}:"
    return f"{i[1]}({i[2]}, {i[3]})"


# ---------- 5. Simulation (executes the TAC) ----------
def execute(code, roads):
    env = dict(roads)
    labels = {i[1]: k for k, i in enumerate(code) if i[0] == "label"}
    val = lambda x: env[x] if x in env else int(x)
    pc, signals, cmps = 0, [], []
    while pc < len(code):
        i = code[pc]
        if i[0] == "=":
            env[i[1]] = val(i[2])
        elif i[0] == "cmp":
            a, b = val(i[2]), val(i[4])
            r = OPS[i[3]](a, b)
            env[i[1]] = r
            cmps.append((a, i[3], b, r))
        elif i[0] == "iftrue" and env[i[1]]:
            pc = labels[i[2]]
            continue
        elif i[0] == "goto":
            pc = labels[i[1]]
            continue
        elif i[0] == "sig":
            signals.append((i[1], i[2], int(i[3])))
        pc += 1

    state = {r: ("RED", None) for r in roads}
    for color, road, dur in signals:
        state[road] = (color.upper(), dur)

    out = [("ok", "Syntax: VALID"), ("ok", "TAC generated successfully"),
           ("input", "INPUT: " + " | ".join(f"{r.upper()} = {c} CARS" for r, c in roads.items()))]
    for r, (st, dur) in state.items():
        out.append((st.lower(), f"{r.upper()} ROAD: {st}"))
        if dur:
            out.append(("detail", f"Duration: {dur} seconds"))
    for a, op, b, r in cmps:
        out.append(("cmp", f"Comparison: {a} {op} {b} \u2192 {str(r).upper()}"))
    for color, road, dur in signals:
        out.append(("action", f"Action: {road.capitalize()} road gets {color} signal."))

    summary = ", ".join(f"{r.capitalize()} {c.upper()} {d}s" for c, r, d in signals)
    return out, state, summary


def run(src):
    res = {"ok": False, "error": None, "tac": [], "console": [], "lights": [], "summary": ""}
    try:
        prog = parse(tokenize(src))
        roads = analyze(prog)
        code = gen_tac(prog)
        res["tac"] = [fmt(i) for i in code]
        console, state, summary = execute(code, roads)
        res["console"] = [{"kind": k, "text": t} for k, t in console]
        res["lights"] = [{"name": r, "state": s, "dur": d} for r, (s, d) in state.items()]
        res["summary"], res["ok"] = summary, True
    except CompileError as e:
        res["error"] = {"kind": e.kind, "msg": e.msg}
        res["summary"] = e.kind
    return res


# =====================================================================
#  SAMPLE PROGRAM + TEST CASES  (from the poster)
# =====================================================================
SOURCE = """road main = {main};
road side = {side};
if main > side then
    green(main, 45);
else
    green(side, 20);
"""

TESTS = [
    (1, "main=40, side=10", "Valid", SOURCE.format(main=40, side=10)),
    (2, "main=10, side=40", "Valid", SOURCE.format(main=10, side=40)),
    (3, "main=0, side=0", "Error", SOURCE.format(main=0, side=0)),
    (4, "missing semicolon", "Error", SOURCE.format(main=40, side=10).replace("side = 10;", "side = 10")),
    (5, "negative values", "Error", SOURCE.format(main=-5, side=10)),
]


# =====================================================================
#  WEB PAGE  (poster layout)
# =====================================================================
PAGE = """<!DOCTYPE html>
<html lang="en"><head><meta charset="UTF-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>TrafficSense</title>
<link href="https://fonts.googleapis.com/css2?family=Fredoka:wght@500;600;700&family=JetBrains+Mono:wght@400;600&family=Nunito:wght@600;700;800&display=swap" rel="stylesheet">
<style>
:root{--ink:#12203a;--blue:#2f8fe0;--pink:#ec5fae;--yellow:#ffc933;--green:#2fb56a;--red:#e5484d;
--purple:#7459e6;--orange:#f28c28;--term:#101c33;--mono:"JetBrains Mono",Consolas,monospace}
*{box-sizing:border-box}
body{margin:0;padding:20px 16px 30px;font-family:"Nunito",system-ui,sans-serif;color:var(--ink);
background:#eaf4ff radial-gradient(#cfe3fa 1.2px,transparent 1.2px);background-size:22px 22px}
.poster{max-width:1180px;margin:0 auto}
/* header */
.head{text-align:center;background:#fff;border:3px solid var(--ink);border-radius:24px;padding:20px 24px 22px;box-shadow:8px 8px 0 var(--yellow)}
.college{margin:0;font:700 1.5rem "Fredoka",sans-serif;letter-spacing:.02em;text-transform:uppercase}
.who{display:inline-block;margin:8px 0 0;padding:4px 22px;background:#f9c6e4;border-radius:10px;font:600 1.5rem "Fredoka",sans-serif}
.reg,.sub{margin:6px 0 0;font-weight:800;font-size:1.05rem}
h1{margin:14px 0 4px;font:700 clamp(3rem,9vw,5.6rem)/1 "Fredoka",sans-serif}
h1 span{color:var(--blue)}
.tag{display:inline-block;margin:0;padding:6px 20px;background:#f9c6e4;border-radius:10px;font:600 1.25rem "Fredoka",sans-serif;color:#b0286f}
/* grid */
.grid{display:grid;grid-template-columns:repeat(6,minmax(0,1fr));gap:18px;margin-top:22px}
.s1,.s2,.s3,.s4,.s5,.s6{grid-column:span 2}.s7,.s8,.stack,.s11{grid-column:span 3}.s12{grid-column:span 6}
.stack{display:flex;flex-direction:column;gap:18px}.stack .box{flex:1}
.box{background:#fff;border:3px solid var(--c);border-radius:18px;padding:16px 18px 18px;display:flex;flex-direction:column;gap:10px;min-width:0}
.box h2{margin:0;display:flex;align-items:center;gap:10px;font:600 1.3rem "Fredoka",sans-serif;color:var(--c)}
.box h2 b{flex:none;display:grid;place-items:center;width:34px;height:34px;border-radius:50%;background:var(--c);color:#fff;font-size:1rem}
.box p{margin:0;line-height:1.55;font-weight:600}
.pink{--c:var(--pink)}.blue{--c:var(--blue)}.green{--c:var(--green)}.yellow{--c:#d9a400}.purple{--c:var(--purple)}.orange{--c:var(--orange)}.teal{--c:#14a3a3}
ul{margin:0;padding-left:20px;line-height:1.7;font-weight:600}
ul.ticks{list-style:none;padding:0}ul.ticks li::before{content:"\\2714";color:var(--blue);margin-right:8px}
/* pipeline + method */
.flow{display:flex;flex-wrap:wrap;align-items:center;gap:8px}
.flow span{padding:8px 12px;border-radius:10px;font-weight:800;font-size:.9rem;background:#dff0ff;border:2px solid var(--blue);text-align:center}
.flow span:nth-child(3n){background:#e4f8d8;border-color:#69c34a}.flow span:nth-child(3n+1){background:#fff3c7;border-color:var(--yellow)}
.flow i{font-style:normal;font-weight:800}
/* key terms */
dl.terms{margin:0;display:grid;grid-template-columns:auto 1fr;gap:8px 12px;align-items:center;font-weight:600}
dl.terms dt{padding:3px 10px;border-radius:8px;font-weight:800;background:#ffe3ef;text-align:center}
dl.terms dt:nth-of-type(2n){background:#e4f8d8}dl.terms dt:nth-of-type(3n){background:#e7e1ff}
dl.terms dd{margin:0;font-size:.92rem}
/* code blocks */
pre{margin:0;padding:14px 16px;border-radius:12px;background:var(--term);color:#e6f0ff;font:400 14px/1.8 var(--mono);overflow-x:auto}
.kw{color:#7cc2ff}.lbl{color:var(--yellow)}.sig{color:#4ee59a}
.out .ok,.out .green{color:#4ee59a}.out .red{color:#ff7b7f}.out .yellow{color:var(--yellow)}
.out .input{color:#7cc2ff}.out .cmp{color:#ffd36b}.out .action{color:#f58ccd}.out .err{color:#ff7b7f}
.outwrap{display:grid;grid-template-columns:1fr auto;gap:14px;align-items:center}
.lights{display:flex;gap:16px}
.lt{text-align:center;font-weight:800;font-size:.8rem;text-transform:uppercase}
.lt div.pole{display:flex;flex-direction:column;gap:6px;padding:8px;background:var(--ink);border-radius:12px;margin-bottom:4px}
.lamp{width:26px;height:26px;border-radius:50%;background:#2c3b5a}
.on-red{background:var(--red);box-shadow:0 0 12px var(--red)}.on-yellow{background:var(--yellow);box-shadow:0 0 12px var(--yellow)}.on-green{background:#35d27d;box-shadow:0 0 12px #35d27d}
/* input form */
form{display:flex;flex-wrap:wrap;gap:10px;align-items:end}
form label{display:grid;gap:3px;font-weight:800;font-size:.85rem}
form input{width:100px;padding:8px 10px;border:2px solid var(--ink);border-radius:10px;font:700 1rem var(--mono)}
form button{padding:9px 18px;border:2px solid var(--ink);border-radius:10px;background:var(--pink);color:#fff;font:700 1rem "Nunito",sans-serif;cursor:pointer;box-shadow:3px 3px 0 var(--ink)}
form button:active{transform:translate(2px,2px);box-shadow:none}
.slogan{align-self:center;font:600 1.15rem "Fredoka",sans-serif;color:var(--blue);text-align:center}
/* real life */
.real{display:grid;grid-template-columns:1fr 1fr;gap:10px}
.real div{padding:10px 12px;border:2px solid #f6c27a;border-radius:12px;background:#fff8ec;font-size:.9rem;font-weight:600;line-height:1.4}
.real strong{display:block;font-size:.98rem;color:#b25e00;margin-bottom:2px}
/* tables */
.sw{display:grid;grid-template-columns:1fr 1fr;gap:12px}.sw h3{margin:0 0 4px;font-size:1rem}
table{width:100%;border-collapse:collapse;font-size:.93rem}
th,td{padding:8px 10px;border:1px solid #bfe6cf;text-align:left;font-weight:600}
th{background:#e6f7ee;font-weight:800}
.pass{color:#12663a;font-weight:800}.fail{color:#a3191e;font-weight:800}
footer{margin-top:18px;padding:12px;text-align:center;background:var(--ink);color:#fff;border-radius:14px;font-weight:700}
@media(max-width:900px){.s1,.s2,.s3,.s4,.s5,.s6,.s7,.s8,.stack,.s11,.s12{grid-column:span 6}.outwrap,.real,.sw{grid-template-columns:1fr}}
</style></head><body><div class="poster">

<header class="head">
  <p class="college">Anand Institute of Higher Technology</p>
  <p class="who">H. Krithika</p>
  <p class="reg">Register No: 310124104046</p>
  <p class="sub">Subject: COMPILER DESIGN</p>
  <h1>Traffic<span>Sense</span></h1>
  <p class="tag">A Domain-Specific Compiler for Adaptive Traffic Signal Control</p>
</header>

<main class="grid">

<section class="box blue s1"><h2><b>1</b>Introduction</h2>
<p>TrafficSense is a software-only educational compiler for a small traffic-rule language. It analyzes the rules, generates intermediate code and provides a visual traffic signal output.</p></section>

<section class="box pink s2"><h2><b>2</b>Problem &amp; Objectives</h2>
<p><b>Problem:</b> Manual traffic control is inefficient and can lead to congestion.</p>
<p><b>Objectives:</b></p>
<ul class="ticks"><li>Design a simple road-rule language.</li><li>Tokenize, parse and validate syntax.</li><li>Generate TAC.</li><li>Visualize selected signal.</li></ul></section>

<section class="box green s3"><h2><b>3</b>System Pipeline</h2>
<div class="flow"><span>Source Code (DSL)</span><i>&rarr;</i><span>Lexical Analysis</span><i>&rarr;</i><span>Syntax Analysis</span><i>&rarr;</i><span>Semantic Analysis</span><i>&rarr;</i><span>TAC Generation</span><i>&rarr;</i><span>Simulation &amp; Output</span></div></section>

<section class="box yellow s4"><h2><b>4</b>Key Terms</h2>
<dl class="terms"><dt>DSL</dt><dd>Domain-Specific Language (custom language).</dd>
<dt>Lexer</dt><dd>Groups characters into tokens.</dd><dt>Parser</dt><dd>Checks grammar.</dd>
<dt>AST</dt><dd>Abstract Syntax Tree.</dd><dt>Symbol Table</dt><dd>Stores declared values.</dd><dt>TAC</dt><dd>Three-Address Code.</dd></dl></section>

<section class="box purple s5"><h2><b>5</b>Sample Source Code</h2>
<pre>{{ code_text }}</pre></section>

<section class="box pink s6"><h2><b>6</b>Three-Address Code (TAC)</h2>
{% if res.ok %}<pre>{% for l in res.tac %}{% if l.endswith(':') %}<span class="lbl">{{ l }}</span>{% elif l.startswith(('if','goto')) %}<span class="kw">{{ l }}</span>{% elif l.startswith(('green','yellow','red')) %}<span class="sig">{{ l }}</span>{% else %}{{ l }}{% endif %}
{% endfor %}</pre>
{% else %}<pre><span class="err" style="color:#ff7b7f">No TAC - fix the error shown in section 7.</span></pre>{% endif %}</section>

<section class="box teal s7"><h2><b>7</b>Expected Sample Output</h2>
<form method="get" action="/"><label>MAIN (cars)<input type="number" name="main" value="{{ main }}"></label>
<label>SIDE (cars)<input type="number" name="side" value="{{ side }}"></label><button>Run</button></form>
<div class="outwrap"><pre class="out">{% for l in res.console %}<div class="{{ l.kind }}">&gt; {{ l.text }}</div>{% endfor %}{% if res.error %}<div class="err">&gt; {{ res.error.kind }}</div><div class="err">&gt; {{ res.error.msg }}</div>{% endif %}</pre>
<div><div class="lights">{% for r in res.lights %}<div class="lt"><div class="pole">{% for c in ['red','yellow','green'] %}<div class="lamp {{ 'on-'+c if r.state.lower()==c else '' }}"></div>{% endfor %}</div>{{ r.name }}</div>{% endfor %}</div>
<p class="slogan">Right Signal<br>Right Time!</p></div></div></section>

<section class="box orange s8"><h2><b>8</b>Real Life Examples</h2>
<div class="real"><div><strong>1. Smart City Traffic</strong>Adjusts signal based on traffic density in real time.</div>
<div><strong>2. Emergency Vehicle Priority</strong>Gives green signal for ambulances and fire trucks.</div>
<div><strong>3. School Zone Crossing</strong>Changes signals during school hours for safety.</div>
<div><strong>4. Festival / Event Traffic</strong>Manages extra traffic during festivals or public events.</div></div></section>

<div class="stack">
<section class="box pink"><h2><b>9</b>Methodology</h2>
<div class="flow"><span>Tokenization</span><i>&rarr;</i><span>Recursive Descent Parsing</span><i>&rarr;</i><span>Semantic Validation</span><i>&rarr;</i><span>TAC Generation</span><i>&rarr;</i><span>Simulation</span></div></section>
<section class="box purple"><h2><b>10</b>Software &amp; Modules</h2>
<div class="sw"><div><h3>Software</h3><ul><li>Python</li><li>Flask</li><li>HTML / CSS / JavaScript</li><li>VS Code</li></ul></div>
<div><h3>Modules</h3><ul><li>Lexer</li><li>Parser / AST</li><li>Symbol Table</li><li>TAC Generator</li><li>Simulator</li></ul></div></div></section>
</div>

<section class="box green s11"><h2><b>11</b>Test Cases</h2>
<table><tr><th>Test Case</th><th>Input / Condition</th><th>Expected Result</th><th>Signal Output</th><th>Status</th></tr>
{% for t in tests %}<tr><td>{{ t.id }}</td><td>{{ t.cond }}</td><td>{{ t.expected }}</td><td>{{ t.out }}</td>
<td class="{{ 'pass' if t.ok else 'fail' }}">{{ 'PASS' if t.ok else 'FAIL' }}</td></tr>{% endfor %}</table></section>

<section class="box blue s12"><h2><b>12</b>Conclusion &amp; Future Scope</h2>
<p>Shows how compiler phases translate traffic-rule source into intermediate code. <b>Next:</b> implement and test backend, connect Flask, add multi-road simulation and pedestrian handling later.</p></section>

</main>
<footer>TrafficSense &nbsp;|&nbsp; Compiler Design Project &nbsp;|&nbsp; H. Krithika &nbsp;|&nbsp; 310124104046</footer>
</div></body></html>"""


@app.route("/")
def home():
    main_raw = request.args.get("main", "40")
    side_raw = request.args.get("side", "10")
    try:
        main, side = int(main_raw), int(side_raw)
        source = SOURCE.format(main=main, side=side)
        res = run(source)
    except ValueError:
        source = "// please enter whole numbers"
        res = {"ok": False, "tac": [], "console": [], "lights": [], "summary": "",
               "error": {"kind": "Invalid input", "msg": "Enter whole numbers only"}}

    tests = []
    for tid, cond, expected, src in TESTS:
        r = run(src)
        actual = "Valid" if r["ok"] else "Error"
        want = {1: "Main GREEN 45s", 2: "Side GREEN 20s", 3: "Invalid input",
                4: "Syntax error", 5: "Validation error"}[tid]
        tests.append({"id": tid, "cond": cond, "expected": expected, "out": r["summary"],
                      "ok": actual == expected and r["summary"] == want})

    return render_template_string(PAGE, code_text=source, res=res, tests=tests,
                                  main=main_raw, side=side_raw)


if __name__ == "__main__":
    app.run(debug=True, port=5000)
