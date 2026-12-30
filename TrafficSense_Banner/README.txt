TrafficSense - A Domain-Specific Compiler for Adaptive Traffic Signal Control
H. Krithika | Register No: 310124104046 | Compiler Design

HOW TO RUN
1. Open this folder in VS Code
2. Terminal -> New Terminal
3. pip install -r requirements.txt      (or: pip install flask)
4. python app.py                        (or: py app.py)
5. Open http://127.0.0.1:5000 in Chrome

WHAT YOU GET
- The banner layout (sections 1-12) as a web page
- Section 7: change MAIN / SIDE cars and click Run
  -> Sample source code (5), TAC (6) and signal output + traffic lights (7) update
- Section 11: the 5 banner test cases run live with PASS/FAIL

COMPILER PHASES (all inside app.py)
Lexer -> Recursive-descent Parser -> Semantic check + Symbol Table -> TAC -> Simulation

LANGUAGE EXAMPLE
road main = 40;
road side = 10;
if main > side then
    green(main, 45);
else
    green(side, 20);
