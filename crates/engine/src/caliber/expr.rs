//! The expressions of a caliber's stop-and-ask triggers: numbers, strings in single quotes,
//! dotted names (`params.lock_gap_factor`, `end.side`, a measure), calls of `abs`, `min`, `max`
//! and of measures, `+ - * /`, comparisons, `and`, `or`, `not` and parentheses. Nothing else:
//! no assignment, no indexing, no code.

#[derive(Debug, Clone, PartialEq)]
pub enum Expr {
    Number(f64),
    Text(String),
    /// A dotted name: its parts.
    Name(Vec<String>),
    Call(String, Vec<Expr>),
    Unary(&'static str, Box<Expr>),
    Binary(&'static str, Box<Expr>, Box<Expr>),
}

#[derive(Debug, Clone, PartialEq)]
enum Token {
    Number(f64),
    Text(String),
    Name(String),
    Op(&'static str),
}

const OPS: [&str; 13] = ["==", "!=", "<=", ">=", "<", ">", "+", "-", "*", "/", "(", ")", ","];

fn tokens(src: &str) -> Result<Vec<Token>, String> {
    let chars: Vec<char> = src.chars().collect();
    let mut out = Vec::new();
    let mut i = 0;
    while i < chars.len() {
        let c = chars[i];
        if c.is_whitespace() {
            i += 1;
        } else if c.is_ascii_digit() || (c == '.' && chars.get(i + 1).is_some_and(char::is_ascii_digit)) {
            let start = i;
            while i < chars.len() && (chars[i].is_ascii_digit() || chars[i] == '.') {
                i += 1;
            }
            if i < chars.len() && (chars[i] == 'e' || chars[i] == 'E') {
                i += 1;
                if i < chars.len() && (chars[i] == '+' || chars[i] == '-') {
                    i += 1;
                }
                while i < chars.len() && chars[i].is_ascii_digit() {
                    i += 1;
                }
            }
            let text: String = chars[start..i].iter().collect();
            out.push(Token::Number(text.parse().map_err(|_| format!("`{text}` is not a number"))?));
        } else if c == '\'' {
            let end = chars[i + 1..].iter().position(|&d| d == '\'').ok_or("a string without its closing quote")?;
            out.push(Token::Text(chars[i + 1..i + 1 + end].iter().collect()));
            i += end + 2;
        } else if c.is_alphabetic() || c == '_' {
            let start = i;
            while i < chars.len() && (chars[i].is_alphanumeric() || chars[i] == '_' || chars[i] == '.') {
                i += 1;
            }
            out.push(Token::Name(chars[start..i].iter().collect()));
        } else {
            let rest: String = chars[i..chars.len().min(i + 2)].iter().collect();
            let op = OPS.iter().find(|op| rest.starts_with(**op)).ok_or_else(|| format!("`{c}` is not part of an expression"))?;
            out.push(Token::Op(op));
            i += op.len();
        }
    }
    Ok(out)
}

struct Parser {
    tokens: Vec<Token>,
    at: usize,
}

impl Parser {
    fn peek(&self) -> Option<&Token> {
        self.tokens.get(self.at)
    }

    fn word(&self, w: &str) -> bool {
        matches!(self.peek(), Some(Token::Name(n)) if n == w)
    }

    fn op(&self, o: &str) -> bool {
        matches!(self.peek(), Some(Token::Op(p)) if *p == o)
    }

    fn or(&mut self) -> Result<Expr, String> {
        let mut left = self.and()?;
        while self.word("or") {
            self.at += 1;
            left = Expr::Binary("or", Box::new(left), Box::new(self.and()?));
        }
        Ok(left)
    }

    fn and(&mut self) -> Result<Expr, String> {
        let mut left = self.not()?;
        while self.word("and") {
            self.at += 1;
            left = Expr::Binary("and", Box::new(left), Box::new(self.not()?));
        }
        Ok(left)
    }

    fn not(&mut self) -> Result<Expr, String> {
        if self.word("not") {
            self.at += 1;
            return Ok(Expr::Unary("not", Box::new(self.not()?)));
        }
        self.comparison()
    }

    fn comparison(&mut self) -> Result<Expr, String> {
        let left = self.sum()?;
        for op in ["==", "!=", "<=", ">=", "<", ">"] {
            if self.op(op) {
                self.at += 1;
                return Ok(Expr::Binary(op, Box::new(left), Box::new(self.sum()?)));
            }
        }
        Ok(left)
    }

    fn sum(&mut self) -> Result<Expr, String> {
        let mut left = self.product()?;
        loop {
            let op = if self.op("+") {
                "+"
            } else if self.op("-") {
                "-"
            } else {
                return Ok(left);
            };
            self.at += 1;
            left = Expr::Binary(op, Box::new(left), Box::new(self.product()?));
        }
    }

    fn product(&mut self) -> Result<Expr, String> {
        let mut left = self.unary()?;
        loop {
            let op = if self.op("*") {
                "*"
            } else if self.op("/") {
                "/"
            } else {
                return Ok(left);
            };
            self.at += 1;
            left = Expr::Binary(op, Box::new(left), Box::new(self.unary()?));
        }
    }

    fn unary(&mut self) -> Result<Expr, String> {
        if self.op("-") {
            self.at += 1;
            return Ok(Expr::Unary("-", Box::new(self.unary()?)));
        }
        self.atom()
    }

    fn atom(&mut self) -> Result<Expr, String> {
        let token = self.tokens.get(self.at).cloned().ok_or("the expression ends early")?;
        self.at += 1;
        match token {
            Token::Number(v) => Ok(Expr::Number(v)),
            Token::Text(t) => Ok(Expr::Text(t)),
            Token::Op("(") => {
                let e = self.or()?;
                if !self.op(")") {
                    return Err("a `(` without its `)`".into());
                }
                self.at += 1;
                Ok(e)
            }
            Token::Name(n) if matches!(n.as_str(), "and" | "or" | "not") => Err(format!("`{n}` where a value belongs")),
            Token::Name(n) => {
                if self.op("(") {
                    self.at += 1;
                    let mut args = Vec::new();
                    if !self.op(")") {
                        loop {
                            args.push(self.or()?);
                            if self.op(",") {
                                self.at += 1;
                                continue;
                            }
                            break;
                        }
                    }
                    if !self.op(")") {
                        return Err(format!("the call of `{n}` has no closing `)`"));
                    }
                    self.at += 1;
                    if n.contains('.') {
                        return Err(format!("`{n}` cannot be called"));
                    }
                    return Ok(Expr::Call(n, args));
                }
                if n.split('.').any(str::is_empty) {
                    return Err(format!("`{n}` is not a name"));
                }
                Ok(Expr::Name(n.split('.').map(str::to_string).collect()))
            }
            Token::Op(o) => Err(format!("`{o}` where a value belongs")),
        }
    }
}

/// Parse an expression, refusing anything outside the language.
pub fn parse(src: &str) -> Result<Expr, String> {
    let mut p = Parser { tokens: tokens(src)?, at: 0 };
    let e = p.or()?;
    if p.at != p.tokens.len() {
        return Err(format!("`{}` after a complete expression", src.chars().take(60).collect::<String>()));
    }
    Ok(e)
}

/// Every dotted name and called function the expression uses.
pub fn names(e: &Expr, out: &mut Vec<(Vec<String>, bool)>) {
    match e {
        Expr::Number(_) | Expr::Text(_) => {}
        Expr::Name(n) => out.push((n.clone(), false)),
        Expr::Call(f, args) => {
            out.push((vec![f.clone()], true));
            args.iter().for_each(|a| names(a, out));
        }
        Expr::Unary(_, a) => names(a, out),
        Expr::Binary(_, a, b) => {
            names(a, out);
            names(b, out);
        }
    }
}

/// The value of an expression: numbers, texts and truth values; `name` gives a dotted name's
/// value (`None`: unknown). Comparisons take two numbers (or two texts for `==` and `!=`), `and`,
/// `or` and `not` truth values; `abs`, `min` and `max` numbers.
pub fn eval(e: &Expr, name: &dyn Fn(&[String]) -> Option<serde_json::Value>) -> Result<serde_json::Value, String> {
    use serde_json::Value;
    let num = |v: &Value, at: &str| v.as_f64().ok_or_else(|| format!("{at}: `{v}` is not a number"));
    let truth = |v: &Value, at: &str| v.as_bool().ok_or_else(|| format!("{at}: `{v}` is not true or false"));
    let number = |x: f64| serde_json::Number::from_f64(x).map(Value::Number).ok_or_else(|| "a result that is not a finite number".to_string());
    Ok(match e {
        Expr::Number(v) => number(*v)?,
        Expr::Text(t) => Value::String(t.clone()),
        Expr::Name(n) => name(n).ok_or_else(|| format!("`{}` has no value", n.join(".")))?,
        Expr::Call(f, args) => {
            let vals = args.iter().map(|a| eval(a, name).and_then(|v| num(&v, f))).collect::<Result<Vec<f64>, String>>()?;
            match (f.as_str(), vals.as_slice()) {
                ("abs", [x]) => number(x.abs())?,
                ("min", [_, ..]) => number(vals.iter().copied().fold(f64::INFINITY, f64::min))?,
                ("max", [_, ..]) => number(vals.iter().copied().fold(f64::NEG_INFINITY, f64::max))?,
                _ => return Err(format!("`{f}` with {} arguments is not evaluated", vals.len())),
            }
        }
        Expr::Unary("not", a) => Value::Bool(!truth(&eval(a, name)?, "not")?),
        Expr::Unary(_, a) => number(-num(&eval(a, name)?, "-")?)?,
        Expr::Binary(op @ ("and" | "or"), a, b) => {
            let x = truth(&eval(a, name)?, op)?;
            // short-circuit: the other side may have no value where this one decides
            if (*op == "and" && !x) || (*op == "or" && x) {
                return Ok(Value::Bool(x));
            }
            Value::Bool(truth(&eval(b, name)?, op)?)
        }
        Expr::Binary(op, a, b) => {
            let (x, y) = (eval(a, name)?, eval(b, name)?);
            match (*op, &x, &y) {
                ("==", Value::String(p), Value::String(q)) => Value::Bool(p == q),
                ("!=", Value::String(p), Value::String(q)) => Value::Bool(p != q),
                _ => {
                    let (p, q) = (num(&x, op)?, num(&y, op)?);
                    match *op {
                        "==" => Value::Bool(p == q),
                        "!=" => Value::Bool(p != q),
                        "<" => Value::Bool(p < q),
                        "<=" => Value::Bool(p <= q),
                        ">" => Value::Bool(p > q),
                        ">=" => Value::Bool(p >= q),
                        "+" => number(p + q)?,
                        "-" => number(p - q)?,
                        "*" => number(p * q)?,
                        "/" => number(p / q)?,
                        _ => return Err(format!("`{op}` is not an operator")),
                    }
                }
            }
        }
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_language_and_nothing_more() {
        let e = parse("closing(end, case) and abs(delta(end, case)) >= params.lock_gap_factor * g(end)").unwrap();
        let mut n = Vec::new();
        names(&e, &mut n);
        let called: Vec<&str> = n.iter().filter(|x| x.1).map(|x| x.0[0].as_str()).collect();
        assert_eq!(called, ["closing", "abs", "delta", "g"]);
        assert!(n.iter().any(|x| x.0 == ["params", "lock_gap_factor"]));
        assert!(parse("(end.side == 'upper' and delta > 0) or (end.side == 'lower' and delta < 0)").is_ok());
        assert!(parse("not -1.5e-3 <= x").is_ok());
        for bad in ["x = 1", "x[0]", "import os", "a and", "(a", "'open", "a.b()", "1 2", "a..b"] {
            assert!(parse(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn evaluated_as_written() {
        use serde_json::{Value, json};
        let env = |n: &[String]| -> Option<Value> {
            match n.join(".").as_str() {
                "end.side" => Some(json!("upper")),
                "delta" => Some(json!(4.6)),
                "g" => Some(json!(3.0)),
                "params.lock_gap_factor" => Some(json!(1.5)),
                _ => None,
            }
        };
        let e = parse("((end.side == 'upper' and delta > 0) or (end.side == 'lower' and delta < 0)) and abs(delta) >= params.lock_gap_factor * g")
            .unwrap();
        assert_eq!(eval(&e, &env), Ok(json!(true)));
        assert_eq!(eval(&parse("abs(-delta) < 1.5 * g").unwrap(), &env), Ok(json!(false)));
        assert_eq!(eval(&parse("max(1, g, -2) - min(4, 2)").unwrap(), &env), Ok(json!(1.0)));
        // the side not taken is not evaluated; a missing name elsewhere is an error
        assert_eq!(eval(&parse("end.side == 'lower' and nothing > 0").unwrap(), &env), Ok(json!(false)));
        assert!(eval(&parse("nothing > 0").unwrap(), &env).unwrap_err().contains("nothing"));
        assert!(eval(&parse("end.side > 0").unwrap(), &env).is_err());
    }
}
