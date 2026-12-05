//! Simultaneous loop congruences by Gaussian elimination over GF(2).
//!
//! Repairing one even loop at a time can send an odd remainder round a cycle of
//! shared curves indefinitely, inflating their counts. Solve the uncoupled curves
//! together instead. Modulo-four loops are lifted through two binary systems.
//! This is a bounded optional repair: retain the incremental solver if either
//! system is inconsistent or the candidate violates any original constraint.
use super::{GOAL_TIE, Intervals, MAX_COUNT, MIN_GOAL};

const MAX_ROWS: usize = 1024;
const MAX_COLUMNS: usize = 4096;

/// A binary system, in increasing incremental-cost column order. Free variables
/// stay zero; this selects a cheap basis, not a minimum-weight binary solution.
fn binary(mut rows: Vec<Vec<u64>>, columns: usize, order: &[usize]) -> Option<Vec<usize>> {
    let mut rank = 0;
    let mut pivots = Vec::new();
    let bit = |row: &[u64], c: usize| row.get(c / 64).copied().unwrap_or(0) >> (c % 64) & 1;
    for &c in order {
        let Some(p) = (rank..rows.len()).find(|&r| bit(&rows[r], c) != 0) else { continue };
        rows.swap(rank, p);
        let (prefix, suffix) = rows.split_at_mut(rank + 1);
        let pivot = prefix.last()?;
        for row in suffix {
            if bit(row, c) != 0 {
                for (v, &a) in row.iter_mut().zip(pivot) {
                    *v ^= a;
                }
            }
        }
        pivots.push(c);
        rank += 1;
        if rank == rows.len() {
            break;
        }
    }
    for row in rows.iter().skip(rank) {
        if bit(row, columns) != 0 {
            return None;
        }
    }
    let mut solution = vec![0usize; columns];
    for (r, &c) in pivots.iter().enumerate().rev() {
        let row = rows.get(r)?;
        let mut value = bit(row, columns) as usize;
        for (j, &v) in solution.iter().enumerate() {
            value ^= (bit(row, j) as usize) & v;
        }
        *solution.get_mut(c)? = value;
    }
    Some(solution)
}

fn system(p: &Intervals, x: &[usize], columns: &[usize], high: bool) -> Option<Vec<Vec<u64>>> {
    let mut rows = Vec::new();
    let mut index = vec![None; x.len()];
    for (j, &c) in columns.iter().enumerate() {
        *index.get_mut(c)? = Some(j);
    }
    for (vars, modulus) in &p.multiple {
        if high && *modulus != 4 {
            continue;
        }
        let sum = vars.iter().try_fold(0usize, |s, &i| s.checked_add(*x.get(i)?))?;
        let remainder = (modulus - sum % modulus) % modulus;
        let mut coefficients = vec![0usize; columns.len()];
        for &v in vars {
            if let Some(j) = *index.get(v)? {
                let c = coefficients.get_mut(j)?;
                *c = (*c + 1) % modulus;
            }
        }
        // 2(a+b)=0 mod 4 constrains the LOW bits of a+b, not the lift.
        let even = *modulus == 4 && coefficients.iter().all(|c| c % 2 == 0);
        let divide = if high || even { 2 } else { 1 };
        if remainder % divide != 0 {
            return None;
        }
        let mut row = vec![0u64; (columns.len() + 1).div_ceil(64)];
        for (j, c) in coefficients.iter().enumerate() {
            let coefficient = if even && !high { c / 2 } else { *c };
            if coefficient % 2 != 0 {
                *row.get_mut(j / 64)? |= 1 << (j % 64);
            }
        }
        if remainder / divide % 2 != 0 {
            *row.get_mut(columns.len() / 64)? |= 1 << (columns.len() % 64);
        }
        rows.push(row);
    }
    Some(rows)
}

pub(super) fn repair(p: &Intervals, x: &[usize], coupled: &[bool]) -> Option<Vec<usize>> {
    if p.multiple.len() > MAX_ROWS || p.multiple.iter().any(|(_, m)| !matches!(m, 2 | 4)) {
        return None;
    }
    let mut used = vec![false; x.len()];
    for (vars, _) in &p.multiple {
        for &v in vars {
            *used.get_mut(v)? = true;
        }
    }
    let columns: Vec<usize> = (0..x.len()).filter(|&i| used[i] && !coupled.get(i).copied().unwrap_or(true) && !p.is_fixed(i)).collect();
    if columns.len() > MAX_COLUMNS {
        return None;
    }
    let costs: Vec<f64> = columns
        .iter()
        .map(|&i| {
            let g = p.goals.get(i).copied().unwrap_or(1.0).max(MIN_GOAL);
            ((x[i] as f64 + 1.0 - g) / g).powi(2) - ((x[i] as f64 - g) / g).powi(2)
        })
        .collect();
    if costs.iter().any(|v| !v.is_finite()) {
        return None;
    }
    let scale = costs.iter().fold(0.0f64, |a, b| a.max(b.abs()));
    let mut pending: Vec<usize> = (0..columns.len()).collect();
    let mut order = Vec::new();
    while !pending.is_empty() {
        let costs: Vec<f64> = pending.iter().map(|&i| costs[i]).collect();
        let k = super::super::tie::min(&costs, GOAL_TIE * scale)?;
        order.push(pending.remove(k));
    }
    let low = binary(system(p, x, &columns, false)?, columns.len(), &order)?;
    let mut trial = x.to_vec();
    for (&c, &d) in columns.iter().zip(&low) {
        *trial.get_mut(c)? = trial.get(c)?.checked_add(d)?;
    }
    let high = binary(system(p, &trial, &columns, true)?, columns.len(), &order)?;
    for (&c, &d) in columns.iter().zip(&high) {
        *trial.get_mut(c)? = trial.get(c)?.checked_add(2 * d)?;
    }
    let sum = |vars: &[usize]| vars.iter().try_fold(0usize, |s, &i| s.checked_add(*trial.get(i)?));
    if trial.iter().any(|&v| v > MAX_COUNT)
        || p.equal.iter().any(|(a, b)| sum(a).zip(sum(b)).is_none_or(|(a, b)| a != b))
        || p.multiple.iter().any(|(v, m)| sum(v).is_none_or(|s| s % m != 0))
        || p.at_least.iter().any(|(v, m)| sum(v).is_none_or(|s| s < *m))
        || p.exceed.iter().any(|(a, b, d)| sum(a).zip(sum(b)).is_none_or(|(a, b)| b.checked_add(*d).is_none_or(|b| a < b)))
    {
        return None;
    }
    Some(trial)
}
