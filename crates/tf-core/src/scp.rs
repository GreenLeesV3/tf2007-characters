//! `.scp` state-machine scripts: the generic interpreter the game's AI, missions and front end run
//! (research/notes/scp-interpreter.md; parser 0x53b8d0/0x547850/0x547d40/0x548340, expressions
//! 0x65e8c0/0x53cbe0, tick 0x548ea0, condition lists 0x548ab0). Game-specific conditions and
//! actions are the host's (`Host`); the generic ones the interpreter owns (Timer, AlwaysTrue, Param,
//! Random; SetState, ResetTimer, Idle) are here.
//!
//! Simplifications, all [INFERRED] and unreachable from the shipped files: an expression character the
//! native lexer does not know ends the expression (native: the token is left unchanged); the
//! whitespace corruption of stored RHS strings is not reproduced (no shipped RHS has a blank); the
//! x87 precision of intermediate arithmetic is f32 here.
use crate::firing::Lcg;

/// Case-insensitive name compare 0x65e9a0: ASCII letters and bytes 0xE0..=0xFF fold by -0x20.
pub fn same_name(a: &str, b: &str) -> bool {
    let fold = |c: char| -> u32 {
        let c = c as u32;
        if (0x61..=0x7a).contains(&c) || (0xe0..=0xff).contains(&c) { c - 0x20 } else { c }
    };
    a.chars().count() == b.chars().count() && a.chars().zip(b.chars()).all(|(x, y)| fold(x) == fold(y))
}

fn contains_fold(hay: &str, needle: &str) -> Option<usize> {
    let h = hay.to_ascii_lowercase();
    h.find(&needle.to_ascii_lowercase())
}

/// atof 0x65bab0: optional '-', digits, optional '.digits'; stops at the first other byte; empty -> 0.
pub fn atof(s: &str) -> f32 {
    let b = s.as_bytes();
    let mut i = 0;
    let neg = b.first() == Some(&b'-');
    if neg {
        i = 1;
    }
    let start = i;
    while i < b.len() && b[i].is_ascii_digit() {
        i += 1;
    }
    if i < b.len() && b[i] == b'.' {
        i += 1;
        while i < b.len() && b[i].is_ascii_digit() {
            i += 1;
        }
    }
    let text = &s[start..i];
    let v: f64 = if text.is_empty() || text == "." { 0.0 } else { format!("0{text}").parse().unwrap_or(0.0) };
    (if neg { -v } else { v }) as f32
}

// ---------------------------------------------------------------------------------------------
// Lexing (2.1, 2.2)

/// Line reader 0x65fa20: `"` toggles quoting (kept), `;` outside quotes comments out the rest of the
/// line, `\r` swallows the next byte, NUL ends the file; lines without a non-blank are skipped.
pub fn lines(text: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut line = String::new();
    let (mut quoted, mut comment) = (false, false);
    let mut chars = text.chars().peekable();
    let flush = |line: &mut String, out: &mut Vec<String>| {
        if line.chars().any(|c| c != ' ' && c != '\t') {
            out.push(std::mem::take(line));
        }
        line.clear();
    };
    while let Some(c) = chars.next() {
        match c {
            '\0' => break,
            '\r' => {
                chars.next();
                flush(&mut line, &mut out);
                quoted = false;
                comment = false;
            }
            '\n' => {
                flush(&mut line, &mut out);
                quoted = false;
                comment = false;
            }
            _ if comment => {}
            ';' if !quoted => comment = true,
            '"' => {
                quoted = !quoted;
                line.push(c);
            }
            _ => line.push(c),
        }
    }
    flush(&mut line, &mut out);
    out
}

/// Tokenizer 0x65e200: separators space/tab/comma outside quotes; quotes join and are dropped; an
/// empty token (`""`) ends the list.
pub fn tokens(line: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut cur = String::new();
    let mut quoted = false;
    let mut had_quote = false;
    for c in line.chars() {
        match c {
            '"' => {
                quoted = !quoted;
                had_quote = true;
            }
            ' ' | '\t' | ',' if !quoted => {
                if !cur.is_empty() {
                    out.push(std::mem::take(&mut cur));
                } else if had_quote {
                    return out;
                }
                had_quote = false;
            }
            _ => cur.push(c),
        }
    }
    if !cur.is_empty() {
        out.push(cur);
    }
    out
}

// ---------------------------------------------------------------------------------------------
// Expressions (2.6, 2.7)

#[derive(Debug, Clone, PartialEq)]
enum Tok {
    Num(f32),
    Ident(String),
    Op(char),
    End,
}

fn lex(s: &[char], pos: &mut usize) -> Tok {
    while *pos < s.len() && (s[*pos] == ' ' || s[*pos] == '\t') {
        // Native corrupts the string here (blank -> '!'): the expression ends at the blank.
        return Tok::End;
    }
    let Some(&c) = s.get(*pos) else { return Tok::End };
    match c {
        '(' | ')' | '*' | '+' | '-' | '/' => {
            *pos += 1;
            Tok::Op(c)
        }
        ';' | '\0' => Tok::End,
        '.' | '0'..='9' => {
            let (mut v, mut f) = (0.0f32, 0.0f32);
            while let Some(&d) = s.get(*pos) {
                if d == '.' {
                    f = 0.1;
                } else if let Some(n) = d.to_digit(10) {
                    if f == 0.0 {
                        v = v * 10.0 + n as f32;
                    } else {
                        v += n as f32 * f;
                        f *= 0.1;
                    }
                } else {
                    break;
                }
                *pos += 1;
            }
            Tok::Num(v)
        }
        c if c.is_ascii_alphabetic() || c == '_' => {
            let start = *pos;
            while s.get(*pos).is_some_and(|c| c.is_ascii_alphanumeric() || *c == '_') {
                *pos += 1;
            }
            Tok::Ident(s[start..*pos].iter().collect())
        }
        _ => Tok::End,
    }
}

struct Expr<'a, F: FnMut(&str) -> f32> {
    s: Vec<char>,
    pos: usize,
    tok: Tok,
    var: &'a mut F,
    dynamic: bool,
}

impl<F: FnMut(&str) -> f32> Expr<'_, F> {
    fn next(&mut self) {
        self.tok = lex(&self.s, &mut self.pos);
    }
    fn expr(&mut self) -> f32 {
        let mut v = self.term();
        while let Tok::Op(c @ ('+' | '-')) = self.tok {
            self.next();
            let r = self.term();
            v = if c == '+' { v + r } else { v - r };
        }
        v
    }
    fn term(&mut self) -> f32 {
        let mut v = self.factor();
        while let Tok::Op(c @ ('*' | '/')) = self.tok {
            self.next();
            let r = self.factor();
            v = if c == '*' { v * r } else { v / r };
        }
        v
    }
    fn factor(&mut self) -> f32 {
        match self.tok.clone() {
            Tok::Op('-') => {
                self.next();
                -self.factor()
            }
            Tok::Op('(') => {
                self.next();
                let v = self.expr();
                // The closing token is consumed unchecked.
                self.next();
                v
            }
            Tok::Num(v) => {
                self.next();
                v
            }
            Tok::Ident(name) => {
                self.dynamic = true;
                self.next();
                (self.var)(&name)
            }
            Tok::End => 1.0,
            Tok::Op(_) => 0.0,
        }
    }
}

/// Evaluator 0x65e8c0 with a variable callback. Returns (value, used an identifier).
pub fn evaluate(text: &str, mut var: impl FnMut(&str) -> f32) -> (f32, bool) {
    let mut e = Expr { s: text.chars().collect(), pos: 0, tok: Tok::End, var: &mut var, dynamic: false };
    e.next();
    let v = e.expr();
    (v, e.dynamic)
}

/// 0x53cbe0 fast path: every byte in 0x01..='9' except '/', or >= 0xD3 -> atof.
fn fast_path(text: &str) -> bool {
    text.chars().all(|c| {
        let c = c as u32;
        ((1..=0x39).contains(&c) && c != 0x2f) || c >= 0xd3
    })
}

// ---------------------------------------------------------------------------------------------
// Scripts

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Op {
    Eq,
    Lt,
    Gt,
    Le,
    Ge,
    Ne,
}

fn relop(t: &str) -> Option<Op> {
    Some(match t {
        "=" | "==" => Op::Eq,
        "<" => Op::Lt,
        ">" => Op::Gt,
        "<=" => Op::Le,
        ">=" => Op::Ge,
        "!=" => Op::Ne,
        _ => return None,
    })
}

#[derive(Debug, Clone, PartialEq)]
pub enum Rhs {
    Const(f32),
    /// Live runtime param `E+0x14 + 4 i`.
    Param(usize),
    /// Identifier expression: evaluated into cache `index` on the first evaluation after a state entry.
    Dynamic { index: usize, text: String },
}

#[derive(Debug, Clone, PartialEq)]
pub struct Cond {
    /// Canonical (table) spelling of the condition name.
    pub name: &'static str,
    pub arg: Option<String>,
    /// Value of the prep function (AlwaysTrue: atof of the argument or 1.0; host preps otherwise).
    pub prep: f32,
    pub op: Op,
    pub rhs: Rhs,
    pub and: bool,
    pub goto: Option<String>,
    pub keep_blocked: bool,
}

#[derive(Debug, Clone, PartialEq)]
pub struct Act {
    pub name: &'static str,
    pub args: Vec<String>,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct RefScript {
    pub script: String,
    pub return_state: String,
    /// 1 = Global only, 2 = Level only, 0 = both.
    pub source: u8,
    pub conds: Vec<Cond>,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct State {
    pub name: String,
    pub conds: Vec<Cond>,
    pub acts: Vec<Act>,
    pub refs: Vec<RefScript>,
}

#[derive(Debug, Clone, PartialEq, Default)]
pub struct Script {
    pub name: String,
    pub states: Vec<State>,
    pub params: [(Option<String>, f32); 4],
    pub refs: Vec<RefScript>,
    pub cond_macros: Vec<(String, Vec<Cond>)>,
    pub act_macros: Vec<(String, Vec<Act>)>,
    /// Lines dropped because a condition / action name is in no table (counted, not silent).
    pub dropped: Vec<String>,
}

impl Script {
    pub fn state(&self, name: &str) -> Option<usize> {
        self.states.iter().position(|s| same_name(&s.name, name))
    }
    pub fn base(&self) -> Option<usize> {
        self.state("Base")
    }
}

/// Names the parser accepts (creature tables 0x6b4bf8 / 0x6b4e38, generic 0x6c0730 / 0x6c0988, as
/// far as the shipped files use them; scp-interpreter.md 4). Unknown names drop their line.
pub const CONDITIONS: &[&str] = &[
    "Module", "Timer", "Message", "AlwaysTrue", "GotOpponent", "RobotForm", "DistanceBetweenOpponent", "OpponentRange",
    "Ability", "CanApproach", "CanOperateSpecialMove", "GetFlag", "HasPickup", "CarForm", "SecondaryForm", "StuckTime",
    "SpecialPhase", "MoodForMelee", "StickToKeyLocation", "OutsideKeyLocation", "PickupAvailable", "DistanceToOrigin",
    "BeenStruckTime", "TolsRemainAsCar", "TolsRemainAsRobot", "TolsTransToCar", "TolsTransToRobot", "OnRoofTime",
    "HasActivePOI", "WalkToLocatorTime", "BeenStruck", "OnPath", "DistanceToOpponentY", "PickupHot", "BlockRequest",
    "Param", "GetEnergy", "OpponentOverlapTime", "DistanceBetweenOpponent2D", "UseTransformMeter", "ForceCar", "Awake",
    "LOSTimer", "OnGround", "TimeOffPath", "TransformMeter", "PlayerHurtingTime", "Speed", "Age", "APIMenuActive",
    "YawToSplinePoint", "PlayerRange", "Random",
];

pub const ACTIONS: &[&str] = &[
    "SendToModule", "CreateModule", "DestroyModule", "DestroyAllModules", "SetDeathPoint", "SetMusic", "SetState",
    "ResetTimer", "IncreasePlayerHealth", "SetFlag", "Idle", "SetStrafe", "Transform", "EngageOpponent",
    "DrawConditionsFromThisScript", "SetPhysicsState", "CarDrive", "SetBlocking", "CreatureBGLoadSync",
    "EngageOpponentWithPickup", "SetWalkToLocatorTimer", "DoAttack", "SetMessage", "CloseStrafe", "SpecialMove",
    "FollowSpline", "ApproachSpline", "FollowLandingSpline", "GoToOrigin", "SetLocator", "GoToLocator", "FlyAway",
    "Retreat", "MoveAwayFromPlayer", "AttackPOI", "EngageOpponentTC", "EngageTCRandom", "GoToKeyLocation",
    "MoveSideways", "SetSpecialPhase", "GoToNearestNode", "HoverAvoid", "HoverAttack", "DropCurrentPickup", "WakeUp",
    "SpecialCharge", "IronHideShoot", "FaceOpponent", "EngageTrackPos", "FollowOpponent", "FollowPlayer", "StandStill",
    "Kill", "BeenHitHard", "SetMinAggression", "SetTransformMeter", "InitFrontEnd", "ActivateGUI", "FadeIn",
    "SetInterrupt", "ClearInterrupt", "SetParam", "SetReturnToState", "ReturnToState",
];

fn table_name(table: &'static [&'static str], name: &str) -> Option<&'static str> {
    table.iter().copied().find(|n| same_name(n, name))
}

/// Parse-time services: included files and condition preps.
pub trait Loader {
    /// Text of an INCLUDEd file (the argument as written, containing ".scp").
    fn include(&mut self, name: &str) -> Option<String>;
    /// Prep value of a host condition (0x417 / 0x412 prep functions); 0 by default.
    fn prep(&mut self, _name: &str, _arg: Option<&str>) -> f32 {
        0.0
    }
}

/// A loader with no includes (tests, single files).
pub struct NoIncludes;
impl Loader for NoIncludes {
    fn include(&mut self, _name: &str) -> Option<String> {
        None
    }
}

struct Parser<'a> {
    script: Script,
    consts: Vec<(String, f32)>,
    loader: &'a mut dyn Loader,
    depth: usize,
}

impl Parser<'_> {
    fn cond_line(&mut self, t: &[String], cache: &mut usize, out: &mut Vec<Cond>) {
        if t.is_empty() {
            return;
        }
        if same_name(&t[0], "OnMacro") {
            let Some(name) = t.get(1) else { return };
            let Some((_, nodes)) = self.script.cond_macros.iter().find(|(n, _)| same_name(n, name)) else {
                self.script.dropped.push(format!("OnMacro {name}: unknown macro"));
                return;
            };
            let mut nodes = nodes.clone();
            if let Some(last) = nodes.last_mut() {
                Self::tail(&t[2..], last);
            }
            out.extend(nodes);
            return;
        }
        if !same_name(&t[0], "IF") {
            return;
        }
        let Some(name) = t.get(1).and_then(|n| table_name(CONDITIONS, n)) else {
            self.script.dropped.push(t.join(" "));
            return;
        };
        let mut i = 2;
        let mut arg = None;
        let mut op = Op::Eq;
        match t.get(i).and_then(|x| relop(x)) {
            Some(o) => {
                op = o;
                i += 1;
            }
            None if t.get(i).is_some() => {
                arg = t.get(i).cloned();
                i += 1;
                if let Some(o) = t.get(i).and_then(|x| relop(x)) {
                    op = o;
                }
                i += 1;
            }
            None => {}
        }
        let rhs_text = t.get(i).cloned().unwrap_or_default();
        i += 1;
        let rhs = self.rhs(&rhs_text, cache);
        let prep = if name == "AlwaysTrue" {
            arg.as_deref().map_or(1.0, atof)
        } else {
            self.loader.prep(name, arg.as_deref())
        };
        let mut c = Cond { name, arg, prep, op, rhs, and: false, goto: None, keep_blocked: false };
        Self::tail(t.get(i..).unwrap_or(&[]), &mut c);
        out.push(c);
    }

    fn tail(t: &[String], c: &mut Cond) {
        match t.first() {
            Some(g) if same_name(g, "goto") => {
                c.goto = t.get(1).cloned();
                c.keep_blocked = t.get(2).is_some_and(|k| same_name(k, "KeepBlockedMessages"));
            }
            Some(a) if same_name(a, "and") => c.and = true,
            _ => {}
        }
    }

    /// 2.5: param substring -> param 0; a PARAM name -> that param; a CONST name -> constant; else
    /// evaluated now (identifiers -> 0, marked dynamic with the next cache index).
    fn rhs(&mut self, text: &str, cache: &mut usize) -> Rhs {
        if contains_fold(text, "param").is_some() {
            return Rhs::Param(0);
        }
        if let Some(i) = self.script.params.iter().position(|(n, _)| n.as_deref().is_some_and(|n| same_name(n, text))) {
            return Rhs::Param(i);
        }
        if let Some((_, v)) = self.consts.iter().find(|(n, _)| same_name(n, text)) {
            return Rhs::Const(*v);
        }
        let (v, dynamic) = evaluate(text, |_| 0.0);
        if dynamic {
            let index = *cache;
            *cache += 1;
            Rhs::Dynamic { index, text: text.into() }
        } else {
            Rhs::Const(v)
        }
    }

    fn act_line(&mut self, t: &[String], out: &mut Vec<Act>) {
        if t.is_empty() {
            return;
        }
        if same_name(&t[0], "DoMacro") {
            let Some(name) = t.get(1) else { return };
            match self.script.act_macros.iter().find(|(n, _)| same_name(n, name)) {
                Some((_, nodes)) => out.extend(nodes.clone()),
                None => self.script.dropped.push(format!("DoMacro {name}: unknown macro")),
            }
            return;
        }
        match table_name(ACTIONS, &t[0]) {
            Some(name) => out.push(Act { name, args: t[1..].iter().take(24).cloned().collect() }),
            None => self.script.dropped.push(t.join(" ")),
        }
    }

    /// Lines of a block up to (not including) a line whose first token is `}`; `{` lines skipped;
    /// a `\` argument continues an action line on the next line.
    fn block(lines: &[String], at: &mut usize) -> Vec<Vec<String>> {
        let mut out: Vec<Vec<String>> = Vec::new();
        let mut continuing = false;
        while *at < lines.len() {
            let t = tokens(&lines[*at]);
            *at += 1;
            if t.first().is_some_and(|f| f == "}") {
                break;
            }
            if t.first().is_some_and(|f| f == "{") {
                continue;
            }
            let more = t.last().is_some_and(|l| l == "\\");
            let t: Vec<String> = t.into_iter().filter(|x| x != "\\").collect();
            if continuing {
                if let Some(last) = out.last_mut() {
                    last.extend(t);
                }
            } else {
                out.push(t);
            }
            continuing = more;
        }
        out
    }

    fn refs(&mut self, lines: &[String], at: &mut usize) -> RefScript {
        let mut r = RefScript::default();
        while *at < lines.len() {
            let t = tokens(&lines[*at]);
            *at += 1;
            let Some(first) = t.first() else { continue };
            if first == "}" {
                break;
            }
            if same_name(first, "CONDITIONS") {
                let mut cache = 0;
                let mut conds = Vec::new();
                for l in Self::block(lines, at) {
                    self.cond_line(&l, &mut cache, &mut conds);
                }
                r.conds = conds;
            } else if let Some(p) = contains_fold(first, "ReturnState") {
                r.return_state = first.get(p + 12..).unwrap_or("").into();
            } else if let Some(p) = contains_fold(first, "Script") {
                r.script = first.get(p + 7..).unwrap_or("").into();
            } else if contains_fold(first, "Source").is_some() {
                r.source = if contains_fold(first, "Global").is_some() { 1 } else if contains_fold(first, "Level").is_some() { 2 } else { 0 };
            }
        }
        r
    }

    fn file(&mut self, text: &str) {
        // CONST table cleared at the start of every file (0x53bb01).
        self.consts.clear();
        let lines = lines(text);
        let mut at = 0;
        let mut state: Option<usize> = None;
        let mut file_refs = true;
        while at < lines.len() {
            let t = tokens(&lines[at]);
            at += 1;
            let Some(first) = t.first().cloned() else { continue };
            if let Some(s) = state {
                // State table: CONDITIONS, ACTIONS, REFERENCESCRIPT, `}`.
                if same_name(&first, "CONDITIONS") {
                    let mut cache = 0;
                    let mut conds = Vec::new();
                    for l in Self::block(&lines, &mut at) {
                        self.cond_line(&l, &mut cache, &mut conds);
                    }
                    self.script.states[s].conds.extend(conds);
                } else if same_name(&first, "ACTIONS") {
                    let mut acts = Vec::new();
                    for l in Self::block(&lines, &mut at) {
                        self.act_line(&l, &mut acts);
                    }
                    self.script.states[s].acts.extend(acts);
                } else if same_name(&first, "REFERENCESCRIPT") {
                    let r = self.refs(&lines, &mut at);
                    self.script.states[s].refs.push(r);
                } else if first == "}" {
                    state = None;
                }
                continue;
            }
            // File table.
            if same_name(&first, "STATE") {
                let name = t.get(1).cloned().unwrap_or_default();
                let st = State { name: name.clone(), ..State::default() };
                // A state named Base goes to the head of the list, others are appended.
                if same_name(&name, "Base") {
                    self.script.states.insert(0, st);
                    state = Some(0);
                } else {
                    self.script.states.push(st);
                    state = Some(self.script.states.len() - 1);
                }
            } else if same_name(&first, "PARAM") {
                let i = t.get(1).map_or(-1, |v| atof(v) as i32);
                if (0..4).contains(&i) {
                    self.script.params[i as usize] = (t.get(2).cloned(), t.get(3).map_or(0.0, |v| atof(v)));
                }
            } else if same_name(&first, "CONST") {
                if let Some(name) = t.get(1) {
                    let v = t.get(2).map_or(0.0, |v| atof(v));
                    self.consts.push((name.chars().take(31).collect(), v));
                }
            } else if same_name(&first, "CONDITIONMACRO") {
                let name = t.get(1).cloned().unwrap_or_default();
                let mut cache = 0;
                let mut conds = Vec::new();
                for l in Self::block(&lines, &mut at) {
                    self.cond_line(&l, &mut cache, &mut conds);
                }
                self.script.cond_macros.push((name, conds));
            } else if same_name(&first, "ACTIONMACRO") {
                let name = t.get(1).cloned().unwrap_or_default();
                let mut acts = Vec::new();
                for l in Self::block(&lines, &mut at) {
                    self.act_line(&l, &mut acts);
                }
                self.script.act_macros.push((name, acts));
            } else if same_name(&first, "REFERENCESCRIPT") {
                let r = self.refs(&lines, &mut at);
                // After an INCLUDE the file-level list pointer is not restored: later ones are lost.
                if file_refs {
                    self.script.refs.push(r);
                }
            } else if same_name(&first, "DERIVEFROMSCRIPT") {
                self.refs(&lines, &mut at);
                self.script.dropped.push("DERIVEFROMSCRIPT (unused by shipped files, not ported)".into());
            } else if same_name(&first, "INCLUDE") {
                if let Some(name) = t.get(1).filter(|n| contains_fold(n, ".scp").is_some()) {
                    match self.loader.include(name) {
                        Some(text) if self.depth < 16 => {
                            self.depth += 1;
                            self.file(&text);
                            self.depth -= 1;
                            file_refs = false;
                        }
                        _ => self.script.dropped.push(format!("INCLUDE {name}: not found")),
                    }
                }
            }
        }
    }
}

/// Parse one script file (with its INCLUDEs merged into it).
pub fn parse(name: &str, text: &str, loader: &mut dyn Loader) -> Script {
    let mut p = Parser { script: Script { name: name.into(), ..Script::default() }, consts: Vec::new(), loader, depth: 0 };
    p.file(text);
    p.script
}

// ---------------------------------------------------------------------------------------------
// Runtime (3)

/// Script search 0x53b520 over the level list, then the global list, then `default`.
#[derive(Debug, Clone, Default)]
pub struct Library {
    pub level: Vec<Script>,
    pub global: Vec<Script>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ScriptRef {
    pub global: bool,
    pub index: usize,
}

impl Library {
    pub fn find(&self, name: &str, level: bool, global: bool, use_default: bool) -> Option<ScriptRef> {
        let find = |list: &[Script], g: bool, n: &str| list.iter().position(|s| same_name(&s.name, n)).map(|index| ScriptRef { global: g, index });
        (if level { find(&self.level, false, name) } else { None })
            .or_else(|| if global { find(&self.global, true, name) } else { None })
            .or_else(|| if use_default { find(&self.global, true, "default") } else { None })
    }
    pub fn get(&self, r: ScriptRef) -> &Script {
        if r.global { &self.global[r.index] } else { &self.level[r.index] }
    }
}

/// Per-action scratch the host's actions may use (`R+0x68..0x9c`, `+0xb2`; cleared at action start).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Scratch {
    /// `R+0x68` (Idle frames, numshots counters, attack bits).
    pub counter: u8,
    pub byte69: u8,
    pub word6a: u16,
    pub dwords: [f32; 12],
    /// `R+0x9c` (Idle seconds, SetBlocking time, elapsed timers).
    pub time: f32,
    pub wordb2: u16,
}

/// What a condition or action sees of the running script.
pub struct View<'a> {
    pub params: &'a [f32; 4],
    pub timer: f32,
    pub script: &'a Script,
}

/// Game-specific conditions, actions and variables (creature tables, actor resolver 0x448cf0).
pub trait Host {
    /// A host condition's value. Called only for names in `CONDITIONS` other than the generic
    /// Timer / AlwaysTrue / Param / Random.
    fn condition(&mut self, name: &'static str, arg: Option<&str>, prep: f32, view: &View, rng: &mut Lcg) -> f32;
    /// A host action: true = done. `first` = first call since the action started.
    fn action(&mut self, name: &'static str, args: &[String], first: bool, dt: f32, scratch: &mut Scratch, rng: &mut Lcg) -> bool;
    /// Actor variables (Aggression, ThrashedMelee, ThrashedPhys, FIRERATE, PICKUPRATE, GangSize,
    /// Health, ...); None = not an actor variable.
    fn variable(&mut self, name: &str) -> Option<f32>;
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
struct Slot {
    cache: [f32; 4],
    reevaluate: bool,
    rest: bool,
}

#[derive(Debug, Clone, PartialEq)]
struct Frame {
    /// Script the entry belongs to (its state or file-level ReferenceScript).
    owner: ScriptRef,
    /// (state index or None for file level, entry index).
    entry: (Option<usize>, usize),
    /// Resolved return state in the owner script.
    return_state: Option<usize>,
}

/// The runner `R` (`A+0xbd0`): 3.1 fields.
#[derive(Debug, Clone)]
pub struct Runner {
    pub root: Option<ScriptRef>,
    pub script: Option<ScriptRef>,
    pub state: Option<usize>,
    pub action: Option<usize>,
    pub pending: Option<usize>,
    pub params: [f32; 4],
    pub timer: f32,
    slots: [Slot; 2],
    first_call: bool,
    keep_blocked: bool,
    stack: Vec<Frame>,
    pub scratch: Scratch,
    pub interrupt: (u8, u8, f32, Option<usize>),
    pub return_to: Option<usize>,
    /// State changes, for traces.
    pub entered: Vec<String>,
}

impl Runner {
    /// Script assignment 0x53c8f0 (without a spawn record: script default params).
    pub fn assign(lib: &Library, script: ScriptRef, state: Option<&str>) -> Runner {
        let s = lib.get(script);
        let mut r = Runner {
            root: Some(script),
            script: Some(script),
            state: None,
            action: None,
            pending: None,
            params: [s.params[0].1, s.params[1].1, s.params[2].1, s.params[3].1],
            timer: 0.0,
            slots: [Slot::default(); 2],
            first_call: false,
            keep_blocked: false,
            stack: Vec::new(),
            scratch: Scratch::default(),
            interrupt: (0, 0, 0.0, None),
            return_to: None,
            entered: Vec::new(),
        };
        r.reassign(lib, script, state.and_then(|n| s.state(n)).or(s.base()));
        r
    }

    fn reassign(&mut self, lib: &Library, script: ScriptRef, state: Option<usize>) {
        self.keep_blocked = false;
        self.script = Some(script);
        if self.root.is_none() {
            self.root = Some(script);
        }
        self.pending = None;
        let s = lib.get(script);
        self.params = [s.params[0].1, s.params[1].1, s.params[2].1, s.params[3].1];
        if let Some(st) = state.or(s.base()) {
            self.enter(lib, st);
        }
        self.interrupt = (0, 0, 0.0, None);
        self.return_to = None;
    }

    /// State entry 3.2.
    fn enter(&mut self, lib: &Library, state: usize) {
        self.keep_blocked = false;
        self.state = Some(state);
        self.pending = None;
        self.slots[0].reevaluate = true;
        let acts = self.script.map_or(0, |s| lib.get(s).states.get(state).map_or(0, |st| st.acts.len()));
        self.action = (acts > 0).then_some(0);
        self.first_call = true;
        if let Some(s) = self.script {
            self.entered.push(lib.get(s).states[state].name.clone());
        }
    }

    pub fn state_name<'a>(&self, lib: &'a Library) -> Option<&'a str> {
        Some(lib.get(self.script?).states.get(self.state?)?.name.as_str())
    }

    /// 0x53c8b0: force a state by name in the current script (damage `TakenHit*`, `Killed`). The
    /// caller then runs one extra tick with the frame dt. Returns false when the state is absent.
    pub fn force(&mut self, lib: &Library, name: &str) -> bool {
        let Some(s) = self.script else { return false };
        match lib.get(s).state(name) {
            Some(st) => {
                self.enter(lib, st);
                true
            }
            None => false,
        }
    }

    fn value(&mut self, text: &str, host: &mut dyn Host, rng: &mut Lcg, script: &Script) -> f32 {
        if fast_path(text) {
            return atof(text);
        }
        let params = self.params;
        evaluate(text, |name| {
            if same_name(name, "Rand") {
                rng.next()
            } else if same_name(name, "false") {
                0.0
            } else if same_name(name, "true") {
                1.0
            } else if same_name(name, "max") {
                f32::MAX
            } else if let Some(v) = host.variable(name) {
                v
            } else if contains_fold(name, "param").is_some() {
                params[0]
            } else if let Some(i) = script.params.iter().position(|(n, _)| n.as_deref().is_some_and(|n| same_name(n, name))) {
                params[i]
            } else {
                atof(name)
            }
        })
        .0
    }

    fn lhs(&mut self, c: &Cond, host: &mut dyn Host, rng: &mut Lcg, script: &Script) -> f32 {
        match c.name {
            "Timer" => self.timer,
            "AlwaysTrue" => c.prep,
            "Random" => rng.next(),
            "Param" => {
                let arg = c.arg.clone().unwrap_or_default();
                self.value(&arg, host, rng, script)
            }
            name => {
                let view = View { params: &self.params, timer: self.timer, script };
                host.condition(name, c.arg.as_deref(), c.prep, &view, rng)
            }
        }
    }

    fn rhs(&mut self, c: &Cond, slot: usize, host: &mut dyn Host, rng: &mut Lcg, script: &Script) -> f32 {
        match &c.rhs {
            Rhs::Const(v) => *v,
            Rhs::Param(i) => self.params[(*i).min(3)],
            Rhs::Dynamic { index, text } => {
                let i = (*index).min(3);
                if self.slots[slot].reevaluate {
                    let v = self.value(text, host, rng, script);
                    self.slots[slot].cache[i] = v;
                }
                self.slots[slot].cache[i]
            }
        }
    }

    /// 0x548ab0: index of the matching node, if any.
    fn conditions(&mut self, conds: &[Cond], slot: usize, host: &mut dyn Host, rng: &mut Lcg, script: &Script) -> Option<usize> {
        let mut matched = None;
        let mut stop = conds.len();
        let mut i = 0;
        while i < conds.len() {
            let c = &conds[i];
            let l = self.lhs(c, host, rng, script);
            let r = self.rhs(c, slot, host, rng, script);
            let ok = match c.op {
                Op::Eq => l == r,
                Op::Ne => l != r || l.is_nan() || r.is_nan(),
                Op::Lt => l < r,
                Op::Gt => l > r,
                Op::Le => l <= r,
                Op::Ge => l >= r,
            };
            if ok {
                if c.and {
                    i += 1;
                    continue;
                }
                matched = Some(i);
                stop = i + 1;
                break;
            }
            // False: skip to the end of an AND chain (dynamic RHS still cached while skipping).
            let mut j = i;
            while conds[j].and && j + 1 < conds.len() {
                j += 1;
                if self.slots[slot].reevaluate {
                    let n = conds[j].clone();
                    self.rhs(&n, slot, host, rng, script);
                }
            }
            i = j + 1;
        }
        if self.slots[slot].rest {
            let from = if matched.is_some() { stop } else { 0 };
            for c in conds.iter().skip(from).cloned().collect::<Vec<_>>() {
                if self.slots[slot].reevaluate {
                    self.rhs(&c, slot, host, rng, script);
                }
            }
        }
        self.slots[slot].reevaluate = false;
        matched
    }

    fn generic_action(&mut self, lib: &Library, act: &Act, first: bool, dt: f32, rng: &mut Lcg, host: &mut dyn Host) -> Option<bool> {
        let script = lib.get(self.script?);
        Some(match act.name {
            "SetState" => {
                if first {
                    self.pending = act.args.first().and_then(|n| script.state(n));
                    if act.args.iter().skip(1).any(|a| same_name(a, "KeepBlockedMessages")) {
                        self.keep_blocked = true;
                    }
                }
                false
            }
            "ResetTimer" => {
                let find = |key: &str| act.args.iter().find_map(|a| contains_fold(a, key).map(|p| a[p + key.len()..].trim_start_matches('=').to_string()));
                let (min, max, time) = (find("mintime"), find("maxtime"), find("time"));
                let min = min.map_or(0.0, |v| self.value(&v, host, rng, script));
                let max = max.map_or(0.0, |v| self.value(&v, host, rng, script));
                if min != 0.0 || max != 0.0 {
                    let u1 = rng.next();
                    let u2 = rng.next();
                    self.timer = (1.0 - u1) * min + u2 * max;
                } else {
                    self.timer = time.map_or(0.0, |v| self.value(&v, host, rng, script));
                }
                true
            }
            "Idle" => {
                if first {
                    let mut seconds = None;
                    let (mut min, mut max, mut frames) = (0.0, 0.0, 0i32);
                    for a in &act.args {
                        if let Some(p) = contains_fold(a, "mintime=") {
                            min = self.value(&a[p + 8..], host, rng, script);
                        } else if let Some(p) = contains_fold(a, "maxtime=") {
                            max = self.value(&a[p + 8..], host, rng, script);
                        } else if let Some(p) = contains_fold(a, "frames=") {
                            frames = (atof(&a[p + 7..]) as i32).clamp(0, 255);
                        } else {
                            seconds = Some(self.value(a, host, rng, script));
                        }
                    }
                    if frames > 0 {
                        self.scratch.counter = frames as u8;
                    }
                    if let Some(s) = seconds {
                        self.scratch.time = s;
                    } else if max > min {
                        self.scratch.time = min + rng.next() * (max - min);
                    }
                    false
                } else if self.scratch.counter > 0 {
                    self.scratch.counter -= 1;
                    self.scratch.counter == 0
                } else if self.scratch.time > 0.0 {
                    self.scratch.time -= dt;
                    self.scratch.time <= 0.0
                } else {
                    false
                }
            }
            _ => return None,
        })
    }

    /// One tick 0x548ea0.
    pub fn tick(&mut self, lib: &Library, host: &mut dyn Host, rng: &mut Lcg, dt: f32) {
        let Some(mut sref) = self.script else { return };
        self.timer += dt;
        // 2. ReferenceScript re-test.
        for i in 0..self.stack.len() {
            let f = self.stack[i].clone();
            let owner = lib.get(f.owner);
            let entry = match f.entry.0 {
                Some(st) => &owner.states[st].refs[f.entry.1],
                None => &owner.refs[f.entry.1],
            };
            if entry.conds.is_empty() {
                continue;
            }
            self.slots[1].reevaluate = true;
            let script = lib.get(sref);
            if self.conditions(&entry.conds, 1, host, rng, script).is_none() {
                self.stack.truncate(i);
                self.reassign(lib, f.owner, f.return_state);
                sref = f.owner;
                break;
            }
        }
        // 3. Auto-return from a referenced script's Base.
        if !self.stack.is_empty() && self.pending.is_none() && self.state.is_some() && self.state == lib.get(sref).base() {
            let f = self.stack.pop().expect("non-empty");
            self.reassign(lib, f.owner, f.return_state);
            sref = f.owner;
        }
        let script = lib.get(sref);
        // 4. Pending / first state.
        if let Some(p) = self.pending {
            self.enter(lib, p);
        } else if self.state.is_none() && !script.states.is_empty() {
            self.enter(lib, 0);
        }
        let Some(state) = self.state else { return };
        // 5. Actions.
        while let Some(ai) = self.action {
            let Some(act) = script.states[state].acts.get(ai).cloned() else {
                self.action = None;
                break;
            };
            let first = self.first_call;
            if first {
                self.scratch = Scratch::default();
                self.first_call = false;
            }
            let done = match self.generic_action(lib, &act, first, dt, rng, host) {
                Some(d) => d,
                None => host.action(act.name, &act.args, first, dt, &mut self.scratch, rng),
            };
            if !done {
                break;
            }
            if self.first_call {
                continue;
            }
            let next = ai + 1;
            if next < script.states[state].acts.len() {
                self.action = Some(next);
                self.first_call = true;
            } else {
                self.action = None;
            }
        }
        // 6. ReferenceScript push (depth < 4): file-level entries, then the state's.
        if self.stack.len() < 4 {
            let entries: Vec<((Option<usize>, usize), RefScript)> = script
                .refs
                .iter()
                .enumerate()
                .map(|(i, r)| ((None, i), r.clone()))
                .chain(script.states[state].refs.iter().enumerate().map(|(i, r)| ((Some(state), i), r.clone())))
                .collect();
            for (entry, r) in entries {
                self.slots[1].reevaluate = true;
                self.slots[1].rest = true;
                if !r.conds.is_empty() && self.conditions(&r.conds, 1, host, rng, script).is_none() {
                    continue;
                }
                let (level, global) = match r.source {
                    1 => (false, true),
                    2 => (true, false),
                    _ => (true, true),
                };
                let Some(target) = lib.find(&r.script, level, global, true).filter(|t| *t != sref) else { continue };
                let tscript = lib.get(target);
                let Some(base) = tscript.base() else { continue };
                self.slots[0].reevaluate = true;
                self.slots[0].rest = true;
                let base_conds = tscript.states[base].conds.clone();
                let hit = self.conditions(&base_conds, 0, host, rng, tscript);
                self.slots[0].rest = false;
                if let Some(goto) = hit.and_then(|i| base_conds[i].goto.as_deref()).and_then(|g| tscript.state(g)).filter(|g| *g != base) {
                    self.stack.push(Frame { owner: sref, entry, return_state: script.state(&r.return_state) });
                    self.reassign(lib, target, Some(goto));
                    self.slots[1].rest = false;
                    return;
                }
            }
            self.slots[1].rest = false;
        }
        // 7. Interrupt countdown.
        if self.interrupt.2 > 0.0 {
            self.interrupt.2 -= dt;
            if self.interrupt.2 <= 0.0 {
                if let Some(t) = self.interrupt.3.take() {
                    self.interrupt.0 = 0;
                    self.enter(lib, t);
                    return;
                }
            }
        }
        // 8. State conditions.
        let conds = script.states[state].conds.clone();
        if let Some(i) = self.conditions(&conds, 0, host, rng, script) {
            let keep = conds[i].keep_blocked;
            if let Some(goto) = conds[i].goto.as_deref().and_then(|g| script.state(g)) {
                self.keep_blocked = keep;
                self.enter(lib, goto);
                self.keep_blocked = false;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    #[test]
    fn lexing_follows_the_line_reader_and_tokenizer() {
        let l = lines("CONST a 1 ; comment\r\n\r\n   \t\nif GetFlag \"Stuck By\",== 1.0\n");
        assert_eq!(l.len(), 2);
        assert_eq!(tokens(&l[0]), vec!["CONST", "a", "1"]);
        assert_eq!(tokens(&l[1]), vec!["if", "GetFlag", "Stuck By", "==", "1.0"]);
        assert_eq!(tokens("a \"\" b"), vec!["a"]);
        assert_eq!(tokens("ab\"c d\"e"), vec!["abc de"]);
    }

    #[test]
    fn expressions_match_the_engine_evaluator() {
        assert_eq!(evaluate("2*3+1", |_| 0.0).0, 7.0);
        assert_eq!(evaluate("-(1+2)*2", |_| 0.0).0, -6.0);
        assert_eq!(evaluate("", |_| 0.0).0, 1.0);
        let (v, d) = evaluate("RAND*2.0", |n| if n == "RAND" { 0.25 } else { 0.0 });
        assert!(d && (v - 0.5).abs() < 1e-6);
        assert!((evaluate("0.75", |_| 0.0).0 - 0.75).abs() < 1e-6);
        assert_eq!(atof("2*3"), 2.0);
        assert_eq!(atof("(1.5)"), 0.0);
        assert_eq!(atof("-1.25x"), -1.25);
    }

    struct H {
        vars: HashMap<&'static str, f32>,
        calls: Vec<String>,
    }
    impl Host for H {
        fn condition(&mut self, name: &'static str, _arg: Option<&str>, _prep: f32, _view: &View, _rng: &mut Lcg) -> f32 {
            *self.vars.get(name).unwrap_or(&0.0)
        }
        fn action(&mut self, name: &'static str, _args: &[String], first: bool, _dt: f32, _s: &mut Scratch, _rng: &mut Lcg) -> bool {
            if first {
                self.calls.push(name.into());
            }
            true
        }
        fn variable(&mut self, name: &str) -> Option<f32> {
            same_name(name, "ThrashedPhys").then_some(0.5)
        }
    }

    const SCRIPT: &str = "CONST Range 2.0\n\
        ConditionMacro Near\n{\n\tif DistanceBetweenOpponent < Range\n}\n\
        state Base\n{\n\tConditions\n\t{\n\t\tif AlwaysTrue == 1.0 goto Alert\n\t}\n}\n\
        state Alert\n{\n\tActions\n\t{\n\t\tSetStrafe\n\t\tResetTimer\n\t}\n\tConditions\n\t{\n\
        \t\tif NoSuchThing == 1 goto Base\n\
        \t\tif GotOpponent == 0.0 goto Base\n\
        \t\tOnMacro Near goto Attack\n\
        \t\tif AlwaysTrue 0.8 > \"ThrashedPhys\" AND\n\t\tif Timer > 1.0 goto Attack\n\t}\n}\n\
        state Attack\n{\n\tActions\n\t{\n\t\tEngageOpponent goalrange=1\n\t\tSetState Alert\n\t\tSetFlag \"never\"\n\t}\n}\n";

    #[test]
    fn parses_states_macros_and_drops_unknown_names() {
        let s = parse("combat", SCRIPT, &mut NoIncludes);
        assert_eq!(s.states.iter().map(|s| s.name.as_str()).collect::<Vec<_>>(), ["Base", "Alert", "Attack"]);
        assert_eq!(s.dropped, vec!["if NoSuchThing == 1 goto Base"]);
        let alert = &s.states[1];
        assert_eq!(alert.conds.len(), 4);
        assert_eq!(alert.conds[1].rhs, Rhs::Const(2.0));
        assert_eq!(alert.conds[1].goto.as_deref(), Some("Attack"));
        assert_eq!(alert.conds[2].prep, 0.8);
        assert_eq!(alert.conds[2].rhs, Rhs::Dynamic { index: 0, text: "ThrashedPhys".into() });
        assert!(alert.conds[2].and);
    }

    #[test]
    fn tick_order_actions_then_conditions_and_setstate_next_tick() {
        let lib = Library { level: vec![], global: vec![parse("combat", SCRIPT, &mut NoIncludes)] };
        let mut host = H { vars: HashMap::from([("GotOpponent", 1.0), ("DistanceBetweenOpponent", 5.0)]), calls: vec![] };
        let mut rng = Lcg::new(1);
        let mut r = Runner::assign(&lib, lib.find("combat", false, true, false).unwrap(), None);
        r.tick(&lib, &mut host, &mut rng, 0.5);
        // Base has no actions; its condition goes to Alert.
        assert_eq!(r.state_name(&lib), Some("Alert"));
        r.tick(&lib, &mut host, &mut rng, 0.5);
        // Alert's actions run (SetStrafe host, ResetTimer generic -> timer 0); conditions: timer 0.
        assert_eq!(host.calls, vec!["SetStrafe"]);
        assert_eq!(r.timer, 0.0);
        assert_eq!(r.state_name(&lib), Some("Alert"));
        r.tick(&lib, &mut host, &mut rng, 1.5);
        // 0.8 > ThrashedPhys (0.5, cached on entry) AND Timer 1.5 > 1 -> Attack.
        assert_eq!(r.state_name(&lib), Some("Attack"));
        r.tick(&lib, &mut host, &mut rng, 0.1);
        // EngageOpponent done, SetState never finishes; the pending state applies next tick.
        assert_eq!(host.calls, vec!["SetStrafe", "EngageOpponent"]);
        assert_eq!(r.state_name(&lib), Some("Attack"));
        r.tick(&lib, &mut host, &mut rng, 0.1);
        assert_eq!(r.state_name(&lib), Some("Alert"));
        // Near macro (distance < 2) wins over the AND chain.
        host.vars.insert("DistanceBetweenOpponent", 1.0);
        r.tick(&lib, &mut host, &mut rng, 0.1);
        assert_eq!(r.state_name(&lib), Some("Attack"));
    }

    #[test]
    fn idle_counts_seconds_and_frames() {
        let text = "state Base\n{\nActions\n{\nIdle 0.25\nIdle frames=2\nSetFlag \"x\"\n}\n}\n";
        let lib = Library { level: vec![], global: vec![parse("t", text, &mut NoIncludes)] };
        let mut host = H { vars: HashMap::new(), calls: vec![] };
        let mut rng = Lcg::new(1);
        let mut r = Runner::assign(&lib, ScriptRef { global: true, index: 0 }, None);
        for _ in 0..3 {
            r.tick(&lib, &mut host, &mut rng, 0.1);
        }
        assert!(host.calls.is_empty());
        r.tick(&lib, &mut host, &mut rng, 0.1); // 0.25 s elapsed -> Idle frames starts
        r.tick(&lib, &mut host, &mut rng, 0.1);
        r.tick(&lib, &mut host, &mut rng, 0.1);
        assert_eq!(host.calls, vec!["SetFlag"]);
    }
}
