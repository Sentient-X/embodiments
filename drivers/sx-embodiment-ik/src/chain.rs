//! One joint path through many: what a body can do in time, not only pose by pose.
//!
//! An arm reaches one pose several ways, and only some of them carry on. A solve that walks one
//! way loses the motion where that way ends; taking the best way at each moment would have the
//! joints jump between ways. [`best_chain`] is given several candidate joint states at every
//! moment (each a whole path grown from another start) and returns the chain through them that
//! reaches the most while no joint outruns its speed.
//!
//! A chain may pass over moments it cannot serve: it leaves one candidate and meets another
//! later, and in between the joints travel straight from one to the other, which takes at least
//! as long as the slowest joint needs. A candidate path on its own is one of the chains wherever
//! it keeps to the speeds, so the answer never reaches less than any one candidate does.

/// The most moments one chain passes over in a row. A longer gap is bridged only through a
/// candidate inside it.
const MOST_PASSED: usize = 20;

/// Every candidate at every moment. All are indexed `[moment][candidate]`.
#[derive(Clone, Copy, Debug)]
pub struct Candidates<'a> {
    /// When each moment is, seconds, increasing.
    pub at_s: &'a [f64],
    pub q: &'a [Vec<Vec<f64>>],
    /// What a candidate is worth at its moment: the share of the hands it puts in place.
    pub gain: &'a [Vec<f64>],
    /// The most each joint moves in a second; `None` where nobody states it, which binds nothing.
    pub speed: &'a [Option<f64>],
}

/// The best chain that ends at a candidate: what it gains, minus what its joints travel, and the
/// candidate before this one.
type Ending = (f64, f64, Option<(usize, usize)>);

/// The chain that gains the most, as `(moment, candidate)` in order of time, and the joints at
/// every moment along it: the candidate's own where the chain stands on one, a straight line
/// between two where it passes over, held before the first and after the last.
///
/// Of two chains that gain the same, the one that moves the joints less is kept. Empty when
/// there is no moment or no candidate.
#[must_use]
pub fn best_chain(candidates: Candidates<'_>) -> (Vec<(usize, usize)>, Vec<Vec<f64>>) {
    let Candidates {
        at_s,
        q,
        gain,
        speed,
    } = candidates;
    let mut best: Vec<Vec<Ending>> = Vec::with_capacity(at_s.len());
    for s in 0..at_s.len() {
        let row = (0..q[s].len())
            .map(|k| {
                let mut found = (gain[s][k], 0.0, None);
                for from in s.saturating_sub(MOST_PASSED + 1)..s {
                    let within = at_s[s] - at_s[from];
                    for (j, before) in best[from].iter().enumerate() {
                        let gained = before.0 + gain[s][k];
                        if gained < found.0 {
                            continue;
                        }
                        let Some(moved) = travel(&q[from][j], &q[s][k], speed, within) else {
                            continue;
                        };
                        let travelled = before.1 - moved;
                        if found.2.is_none() || gained > found.0 || travelled > found.1 {
                            found = (gained, travelled, Some((from, j)));
                        }
                    }
                }
                found
            })
            .collect();
        best.push(row);
    }
    let mut end: Option<(usize, usize)> = None;
    for (s, row) in best.iter().enumerate() {
        for (k, here) in row.iter().enumerate() {
            let better = end.is_none_or(|(a, b)| {
                let kept = best[a][b];
                here.0 > kept.0 || (here.0 >= kept.0 && here.1 > kept.1)
            });
            if better {
                end = Some((s, k));
            }
        }
    }
    let mut chain = Vec::new();
    while let Some((s, k)) = end {
        chain.push((s, k));
        end = best[s][k].2;
    }
    chain.reverse();
    let joints = along(&chain, at_s, q);
    (chain, joints)
}

/// How far the joints go from `a` to `b`, summed; `None` when one cannot in `within` seconds.
fn travel(a: &[f64], b: &[f64], speed: &[Option<f64>], within: f64) -> Option<f64> {
    let mut sum = 0.0;
    for ((x, y), limit) in a.iter().zip(b).zip(speed) {
        let moved = (x - y).abs();
        if limit.is_some_and(|limit| moved > limit * within + 1e-9) {
            return None;
        }
        sum += moved;
    }
    Some(sum)
}

fn along(chain: &[(usize, usize)], at_s: &[f64], q: &[Vec<Vec<f64>>]) -> Vec<Vec<f64>> {
    let (Some(&first), Some(&last)) = (chain.first(), chain.last()) else {
        return Vec::new();
    };
    let mut next = 0;
    (0..at_s.len())
        .map(|s| {
            while next < chain.len() && chain[next].0 < s {
                next += 1;
            }
            if s <= first.0 {
                return q[first.0][first.1].clone();
            }
            if s >= last.0 {
                return q[last.0][last.1].clone();
            }
            let (a, b) = (chain[next - 1], chain[next]);
            let share = (at_s[s] - at_s[a.0]) / (at_s[b.0] - at_s[a.0]);
            q[a.0][a.1]
                .iter()
                .zip(&q[b.0][b.1])
                .map(|(x, y)| x + share * (y - x))
                .collect()
        })
        .collect()
}

#[cfg(test)]
// Whole gains of one a moment, summed exactly.
#[allow(clippy::float_cmp)]
mod tests {
    use super::*;

    fn seconds(n: usize) -> Vec<f64> {
        (0..n).map(|s| s as f64 * 0.1).collect()
    }

    /// `ways[k][s]`: one joint's position along way `k`.
    fn states(ways: &[Vec<f64>]) -> Vec<Vec<Vec<f64>>> {
        (0..ways[0].len())
            .map(|s| ways.iter().map(|way| vec![way[s]]).collect())
            .collect()
    }

    /// The chain at ten moments a second with one speed for the one joint: what it gains, the
    /// chain and the joints.
    fn follow(
        q: &[Vec<Vec<f64>>],
        gain: &[Vec<f64>],
        speed: Option<f64>,
    ) -> (f64, Vec<(usize, usize)>, Vec<Vec<f64>>) {
        let at_s = seconds(q.len());
        let speed = &[speed];
        let (chain, joints) = best_chain(Candidates {
            at_s: &at_s,
            q,
            gain,
            speed,
        });
        let gained = chain.iter().map(|&(s, k)| gain[s][k]).sum();
        (gained, chain, joints)
    }

    fn fastest(q: &[Vec<f64>]) -> f64 {
        q.windows(2)
            .map(|w| (w[1][0] - w[0][0]).abs() / 0.1)
            .fold(0.0, f64::max)
    }

    #[test]
    fn it_changes_way_where_one_ends_and_takes_the_time_that_needs() {
        // Way 0 serves the first half, way 1 the second; they are 1 rad apart.
        let q = states(&[vec![0.0; 30], vec![1.0; 30]]);
        let gain: Vec<Vec<f64>> = (0..30)
            .map(|s| {
                if s < 15 {
                    vec![1.0, 0.0]
                } else {
                    vec![0.0, 1.0]
                }
            })
            .collect();
        let (gained, _, joints) = follow(&q, &gain, Some(2.5));
        // 1 rad at 2.5 rad/s is four steps, three moments of them passed over.
        assert_eq!(gained, 27.0);
        assert!(fastest(&joints) <= 2.5 + 1e-6, "{}", fastest(&joints));
        // With no speed stated nothing binds: it changes at once.
        assert_eq!(follow(&q, &gain, None).0, 30.0);
    }

    #[test]
    fn it_never_gains_less_than_one_way_kept_throughout() {
        let wave: Vec<f64> = (0..40).map(|s| (f64::from(s) * 0.1).sin()).collect();
        let other: Vec<f64> = wave.iter().map(|v| v + 2.0).collect();
        let q = states(&[wave, other]);
        let gain: Vec<Vec<f64>> = (0..40)
            .map(|s| [s % 7 != 0, s % 3 == 0].map(|on| if on { 1.0 } else { 0.0 }))
            .map(Vec::from)
            .collect();
        let (gained, _, joints) = follow(&q, &gain, Some(2.5));
        for way in 0..2 {
            let alone: f64 = gain.iter().map(|row| row[way]).sum();
            assert!(gained >= alone);
        }
        assert!(fastest(&joints) <= 2.5 + 1e-6);
    }

    #[test]
    fn of_two_that_gain_the_same_it_keeps_the_stiller() {
        let q = states(&[vec![0.0, 0.2, 0.0, 0.2], vec![0.1; 4]]);
        let gain = vec![vec![1.0, 1.0]; 4];
        let (_, chain, _) = follow(&q, &gain, None);
        assert!(chain.iter().all(|&(_, k)| k == 1), "{chain:?}");
    }

    #[test]
    fn nothing_to_follow_is_no_chain() {
        assert_eq!(follow(&[], &[], None), (0.0, Vec::new(), Vec::new()));
    }
}
