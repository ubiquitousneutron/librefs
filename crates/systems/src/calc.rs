//! MSFS calculator code (RPN) evaluator.
//!
//! Covers the subset behavior XML and gauges actually use:
//! `(A:NAME:idx, unit)` and `(L:NAME, unit)` reads, `(>L:NAME, unit)`
//! and `(>A:NAME, unit)` writes, `(>K:EVENT)` key events,
//! `(>H:EVENT)` HTML events, arithmetic, comparison and logic
//! operators, the usual math functions, `d`/`p` stack ops,
//! `sp0`..`sp9`/`l0`..`l9` registers, and `if{ } els{ }` blocks.
//! Anything else is an error naming the token, never a silent 0.
//!
//! The result is the top of the stack, or 0 for an empty stack
//! (assignment-only code such as `1 (>L:FOO, bool)`).

use crate::store::{split_index, SimStore};
use anyhow::{bail, Result};

#[derive(Debug, Clone, PartialEq)]
enum Token {
    Number(f64),
    /// (A:NAME:idx, unit) style read. Prefix is A, L, E or P.
    Read {
        prefix: char,
        name: String,
        unit: String,
    },
    /// (>L:NAME, unit) style write, pops the stack.
    Write {
        prefix: char,
        name: String,
        unit: String,
    },
    Word(String),
    If,
    Els,
    CloseBrace,
}

fn tokenize(code: &str) -> Result<Vec<Token>> {
    let bytes = code.as_bytes();
    let mut tokens = Vec::new();
    let mut i = 0;
    while i < bytes.len() {
        let c = bytes[i] as char;
        if c.is_whitespace() {
            i += 1;
            continue;
        }
        if c == '(' {
            let end = code[i..]
                .find(')')
                .map(|e| i + e)
                .ok_or_else(|| anyhow::anyhow!("unterminated ( in calculator code"))?;
            tokens.push(parse_group(&code[i + 1..end])?);
            i = end + 1;
            continue;
        }
        if c == '}' {
            tokens.push(Token::CloseBrace);
            i += 1;
            continue;
        }
        // Bare word or number up to whitespace or a brace.
        let start = i;
        while i < bytes.len()
            && !(bytes[i] as char).is_whitespace()
            && bytes[i] != b'}'
            && bytes[i] != b'{'
        {
            i += 1;
        }
        let word = &code[start..i];
        let lower = word.to_lowercase();
        if lower == "if" && i < bytes.len() && bytes[i] == b'{' {
            tokens.push(Token::If);
            i += 1;
        } else if lower == "els" && i < bytes.len() && bytes[i] == b'{' {
            tokens.push(Token::Els);
            i += 1;
        } else if let Ok(number) = word.parse::<f64>() {
            tokens.push(Token::Number(number));
        } else if !word.is_empty() {
            tokens.push(Token::Word(lower));
        }
        if i < bytes.len() && bytes[i] == b'{' {
            bail!("unexpected {{ after {:?} in calculator code", word);
        }
    }
    Ok(tokens)
}

fn parse_group(inner: &str) -> Result<Token> {
    let inner = inner.trim();
    let (write, rest) = match inner.strip_prefix('>') {
        Some(rest) => (true, rest.trim()),
        None => (false, inner),
    };
    let Some((prefix, rest)) = rest.split_once(':') else {
        bail!("bad calculator group ({})", inner);
    };
    let prefix = prefix
        .trim()
        .chars()
        .next()
        .unwrap_or('?')
        .to_ascii_uppercase();
    let (name, unit) = match rest.rsplit_once(',') {
        Some((name, unit)) => (name.trim().to_owned(), unit.trim().to_owned()),
        None => (rest.trim().to_owned(), "number".to_owned()),
    };
    if write {
        Ok(Token::Write { prefix, name, unit })
    } else {
        Ok(Token::Read { prefix, name, unit })
    }
}

struct Eval<'a> {
    store: &'a mut SimStore,
    stack: Vec<f64>,
    registers: [f64; 10],
}

impl Eval<'_> {
    fn pop(&mut self, what: &str) -> Result<f64> {
        self.stack
            .pop()
            .ok_or_else(|| anyhow::anyhow!("stack underflow at {}", what))
    }

    fn binary(&mut self, what: &str, f: impl Fn(f64, f64) -> f64) -> Result<()> {
        let b = self.pop(what)?;
        let a = self.pop(what)?;
        self.stack.push(f(a, b));
        Ok(())
    }

    fn unary(&mut self, what: &str, f: impl Fn(f64) -> f64) -> Result<()> {
        let a = self.pop(what)?;
        self.stack.push(f(a));
        Ok(())
    }

    fn word(&mut self, word: &str) -> Result<()> {
        let truth = |v: f64| v != 0.0;
        match word {
            "+" => self.binary(word, |a, b| a + b),
            "-" => self.binary(word, |a, b| a - b),
            "*" => self.binary(word, |a, b| a * b),
            "/" => self.binary(word, |a, b| if b == 0.0 { 0.0 } else { a / b }),
            "%" => self.binary(word, |a, b| if b == 0.0 { 0.0 } else { a % b }),
            "==" | "=" => self.binary(word, |a, b| (a == b) as i32 as f64),
            "!=" => self.binary(word, |a, b| (a != b) as i32 as f64),
            "<" => self.binary(word, |a, b| (a < b) as i32 as f64),
            ">" => self.binary(word, |a, b| (a > b) as i32 as f64),
            "<=" => self.binary(word, |a, b| (a <= b) as i32 as f64),
            ">=" => self.binary(word, |a, b| (a >= b) as i32 as f64),
            "&&" | "and" => self.binary(word, |a, b| (truth(a) && truth(b)) as i32 as f64),
            "||" | "or" => self.binary(word, |a, b| (truth(a) || truth(b)) as i32 as f64),
            "!" | "not" => self.unary(word, |a| (!truth(a)) as i32 as f64),
            "&" => self.binary(word, |a, b| ((a as i64) & (b as i64)) as f64),
            "|" => self.binary(word, |a, b| ((a as i64) | (b as i64)) as f64),
            "^" => self.binary(word, |a, b| ((a as i64) ^ (b as i64)) as f64),
            "~" => self.unary(word, |a| (!(a as i64)) as f64),
            "min" => self.binary(word, f64::min),
            "max" => self.binary(word, f64::max),
            "pow" => self.binary(word, f64::powf),
            "atan2" | "atg2" => self.binary(word, f64::atan2),
            "hypot" => self.binary(word, f64::hypot),
            "abs" => self.unary(word, f64::abs),
            "int" | "flr" => self.unary(word, f64::floor),
            "ceil" => self.unary(word, f64::ceil),
            "near" | "round" => self.unary(word, f64::round),
            "sqrt" => self.unary(word, f64::sqrt),
            "sqr" => self.unary(word, |a| a * a),
            "exp" => self.unary(word, f64::exp),
            "ln" => self.unary(word, f64::ln),
            "log" => self.unary(word, f64::log10),
            "sin" => self.unary(word, f64::sin),
            "cos" => self.unary(word, f64::cos),
            "tan" => self.unary(word, f64::tan),
            "asin" => self.unary(word, f64::asin),
            "acos" => self.unary(word, f64::acos),
            "atan" | "atg" => self.unary(word, f64::atan),
            // dgrd converts degrees to radians, rddg the reverse.
            "dgrd" => self.unary(word, f64::to_radians),
            "rddg" => self.unary(word, f64::to_degrees),
            "sgn" => self.unary(word, f64::signum),
            "d" => {
                let a = self.pop(word)?;
                self.stack.push(a);
                self.stack.push(a);
                Ok(())
            }
            "p" => {
                self.pop(word)?;
                Ok(())
            }
            "r" => {
                let b = self.pop(word)?;
                let a = self.pop(word)?;
                self.stack.push(b);
                self.stack.push(a);
                Ok(())
            }
            // x lo hi rng -> 1 when lo <= x <= hi
            "rng" => {
                let hi = self.pop(word)?;
                let lo = self.pop(word)?;
                let x = self.pop(word)?;
                self.stack.push((x >= lo && x <= hi) as i32 as f64);
                Ok(())
            }
            // x lo hi /-/ and /+/ clamp in FS syntax; also `clamp`.
            "/-/" | "/+/" | "clamp" => {
                let hi = self.pop(word)?;
                let lo = self.pop(word)?;
                let x = self.pop(word)?;
                self.stack.push(x.clamp(lo.min(hi), lo.max(hi)));
                Ok(())
            }
            "quit" => Ok(()),
            _ => {
                if let Some(reg) = word
                    .strip_prefix("sp")
                    .and_then(|n| n.parse::<usize>().ok())
                {
                    if reg < 10 {
                        self.registers[reg] = self.pop(word)?;
                        return Ok(());
                    }
                }
                if let Some(reg) = word.strip_prefix('l').and_then(|n| n.parse::<usize>().ok()) {
                    if reg < 10 {
                        self.stack.push(self.registers[reg]);
                        return Ok(());
                    }
                }
                if let Some(reg) = word.strip_prefix('s').and_then(|n| n.parse::<usize>().ok()) {
                    if reg < 10 {
                        self.registers[reg] = *self
                            .stack
                            .last()
                            .ok_or_else(|| anyhow::anyhow!("stack underflow at {}", word))?;
                        return Ok(());
                    }
                }
                bail!("unsupported calculator token {:?}", word)
            }
        }
    }

    fn run(&mut self, tokens: &[Token]) -> Result<()> {
        let mut i = 0;
        while i < tokens.len() {
            match &tokens[i] {
                Token::Number(n) => self.stack.push(*n),
                Token::Read { prefix, name, unit } => {
                    let (base, index) = split_index(name);
                    let value = match prefix {
                        'A' => self.store.get_simvar(&base, index, unit),
                        'L' => self.store.get_lvar(&base, index, unit),
                        // Environment and parameter reads have no
                        // source yet; record them like unwritten
                        // simvars instead of failing the whole code.
                        'E' | 'P' => {
                            self.store
                                .unwritten_reads
                                .insert(format!("{prefix}:{base}"));
                            0.0
                        }
                        other => bail!("unsupported calculator prefix {}: in ({})", other, name),
                    };
                    self.stack.push(value);
                }
                Token::Write { prefix, name, unit } => match prefix {
                    'L' => {
                        let value = self.pop("L write")?;
                        let (base, index) = split_index(name);
                        self.store.set_lvar(&base, index, value, unit);
                    }
                    'A' => {
                        let value = self.pop("A write")?;
                        let (base, index) = split_index(name);
                        self.store.set_simvar(&base, index, value, unit);
                    }
                    'K' => {
                        let data = self.stack.pop().unwrap_or(0.0);
                        self.store.trigger_key_event(name, data);
                    }
                    'H' => {
                        self.store.html_events.push(name.clone());
                    }
                    other => bail!(
                        "unsupported calculator write prefix {}: in (>{})",
                        other,
                        name
                    ),
                },
                Token::Word(word) => self.word(word)?,
                Token::If => {
                    let condition = self.pop("if")? != 0.0;
                    let (then, els, next) = split_if(tokens, i)?;
                    if condition {
                        self.run(then)?;
                    } else if let Some(els) = els {
                        self.run(els)?;
                    }
                    i = next;
                    continue;
                }
                Token::Els | Token::CloseBrace => bail!("unbalanced if/els block"),
            }
            i += 1;
        }
        Ok(())
    }
}

/// At an `if{`, return the then slice, optional els slice, and the
/// index just past the whole construct. Layout is
/// `if{ then } els{ els }` with nesting inside either block.
fn split_if(tokens: &[Token], start: usize) -> Result<(&[Token], Option<&[Token]>, usize)> {
    fn block_end(tokens: &[Token], open: usize) -> Result<usize> {
        let mut depth = 0usize;
        for (offset, token) in tokens[open..].iter().enumerate() {
            match token {
                Token::If | Token::Els => depth += 1,
                Token::CloseBrace => {
                    depth -= 1;
                    if depth == 0 {
                        return Ok(open + offset);
                    }
                }
                _ => {}
            }
        }
        bail!("unbalanced if/els block")
    }
    let then_end = block_end(tokens, start)?;
    let then = &tokens[start + 1..then_end];
    if matches!(tokens.get(then_end + 1), Some(Token::Els)) {
        let els_end = block_end(tokens, then_end + 1)?;
        Ok((then, Some(&tokens[then_end + 2..els_end]), els_end + 1))
    } else {
        Ok((then, None, then_end + 1))
    }
}

/// Evaluate calculator code against the store. Side effects (LVar
/// writes, key events) land in the store.
pub fn execute(store: &mut SimStore, code: &str) -> Result<f64> {
    let tokens = tokenize(code)?;
    let mut eval = Eval {
        store,
        stack: Vec::new(),
        registers: [0.0; 10],
    };
    eval.run(&tokens)?;
    Ok(eval.stack.pop().unwrap_or(0.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gear_anim_code_shape() {
        let mut store = SimStore::new();
        store.set_simvar("GEAR POSITION:0", 0, 80.0, "percent");
        // FBW gear: percent over 100 scaled by ANIM_LENGTH 200.
        let frame = execute(&mut store, "(A:GEAR POSITION:0, percent over 100) 200 *").unwrap();
        assert!((frame - 160.0).abs() < 1e-9);
    }

    #[test]
    fn writes_events_and_if() {
        let mut store = SimStore::new();
        store.set_simvar("SIM ON GROUND", 0, 1.0, "bool");
        execute(&mut store, "(A:SIM ON GROUND, bool) if{ 1 (>L:XMLVAR_PARKED, bool) } els{ 0 (>L:XMLVAR_PARKED, bool) }").unwrap();
        assert_eq!(store.get_lvar("XMLVAR_PARKED", 0, "bool"), 1.0);
        execute(&mut store, "1 (>K:GEAR_SET)").unwrap();
        assert_eq!(store.key_events[0].name, "GEAR SET");
        assert_eq!(store.key_events[0].data, 1.0);
    }

    #[test]
    fn nested_if_and_registers() {
        let mut store = SimStore::new();
        let v = execute(&mut store, "5 sp0 l0 3 > if{ l0 2 * } els{ 0 }").unwrap();
        assert_eq!(v, 10.0);
        let v = execute(&mut store, "1 if{ 0 if{ 9 } els{ 7 } } els{ 3 }").unwrap();
        assert_eq!(v, 7.0);
    }

    #[test]
    fn visibility_and_errors() {
        let mut store = SimStore::new();
        store.set_lvar("SHOW_CONES", 0, 0.0, "bool");
        assert_eq!(execute(&mut store, "(L:SHOW_CONES, bool)").unwrap(), 0.0);
        assert!(execute(&mut store, "1 frobnicate").is_err());
        assert!(execute(&mut store, "(A:X, number) +").is_err());
    }
}
