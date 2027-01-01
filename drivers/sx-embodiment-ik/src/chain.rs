//! One joint path through many: what a body can do in time, not only pose by pose.
//!
//! An arm reaches one pose several ways, and only some of them carry on. A solve that walks one
//! way loses the motion where that way ends; taking the best way at each moment would have the
//! joints jump between ways. [`best_chain`] is given several candidate joint states at every
//! moment (each a whole path grown from another start) and returns the chain through them that
//! is [`Worth`] the most while no joint outruns its speed: the most goals reached, and of the
//! chains that reach as many the one that costs least.
//!
//! A chain may pass over moments it cannot serve: it leaves one candidate and meets another
//! later, and in between the joints travel straight from one to the other, which takes at least
//! as long as the slowest joint needs. A candidate path on its own is one of the chains wherever
//! it keeps to the speeds, so the answer never reaches less than any one candidate does.

/// The longest a chain passes over, seconds. A longer stretch is bridged only through a
/// candidate inside it.
const PASSED_S: f64 = 2.0;
/// What a second spent far off every goal costs, in radians of joint travel. A moment that is
/// reached costs nothing but the travel, so of two paths that reach as much the stiller is kept;
/// a moment that is missed is worth some travel to miss by less.
const FAR_OFF: f64 = 30.0;

/// What a path is worth: first what it reaches, then what it costs.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Worth {
    /// The goals reached, over all tools and moments.
    pub reached: usize,
    /// What the joints travel, summed (radians, and metres of a sliding joint), and
    /// for each second a goal is missed, how far off it was.
    pub cost: f64,
}

impl Worth {
    #[must_use]
    pub fn beats(&self, other: &Self) -> bool {
        self.reached > other.reached || (self.reached == other.reached && self.cost < other.cost)
    }
}

/// Every candidate at every moment. All are indexed `[moment][candidate]`.
#[derive(Clone, Copy, Debug)]
pub struct Candidates<'a> {
    /// When each moment is, seconds, increasing.
    pub at_s: &'a [f64],
    pub q: &'a [Vec<Vec<f64>>],
    /// How many goals a candidate reaches at its moment.
    pub reached: &'a [Vec<usize>],
    /// How far off it is there: 0 where it reaches every goal, 1 where it is far from all.
    pub off: &'a [Vec<f64>],
    /// The most each joint moves in a second; `None` where nobody states it, which binds nothing.
    pub speed: &'a [Option<f64>],
}

/// The chain kept.
#[derive(Clone, Debug, PartialEq)]
pub struct Chain {
    /// The candidates it goes through, `(moment, candidate)`, in order of time.
    pub through: Vec<(usize, usize)>,
    /// The joints at every moment: the candidate's own where the chain stands on one, a
    /// straight line between two where it passes over, held before the first and after the last.
    pub q: Vec<Vec<f64>>,
    pub worth: Worth,
}

/// The best chain that ends at a candidate, and the candidate before this one.
type Ending = (Worth, Option<(usize, usize)>);

/// The chain worth the most; `None` when there is no moment or no candidate.
#[must_use]
pub fn best_chain(candidates: Candidates<'_>) -> Option<Chain> {
    let Candidates {
        at_s,
        q,
        reached,
        off,
        speed,
    } = candidates;
    let lasts = lasts(at_s);
    // What passing over everything before a moment costs.
    let mut before = vec![0.0];
    for (s, lasts) in lasts.iter().enumerate() {
        before.push(before[s] + FAR_OFF * lasts);
    }
    let mut best: Vec<Vec<Ending>> = Vec::with_capacity(at_s.len());
    for s in 0..at_s.len() {
        let row = (0..q[s].len())
            .map(|k| {
                let here = FAR_OFF * lasts[s] * off[s][k];
                let mut found = (
                    Worth {
                        reached: reached[s][k],
                        cost: before[s] + here,
                    },
                    None,
                );
                for from in (0..s).rev() {
                    let within = at_s[s] - at_s[from];
                    if from + 1 < s && within > PASSED_S {
                        break;
                    }
                    let passed = before[s] - before[from + 1];
                    for (j, (kept, _)) in best[from].iter().enumerate() {
                        let mut worth = Worth {
                            reached: kept.reached + reached[s][k],
                            cost: kept.cost + passed + here,
                        };
                        if !worth.beats(&found.0) {
                            continue;
                        }
                        let Some(moved) = travel(&q[from][j], &q[s][k], speed, within) else {
                            continue;
                        };
                        worth.cost += moved;
                        if worth.beats(&found.0) {
                            found = (worth, Some((from, j)));
                        }
                    }
                }
                found
            })
            .collect();
        best.push(row);
    }
    let mut end: Option<(Worth, (usize, usize))> = None;
    for (s, row) in best.iter().enumerate() {
        let after = before[at_s.len()] - before[s + 1];
        for (k, (kept, _)) in row.iter().enumerate() {
            let worth = Worth {
                cost: kept.cost + after,
                ..*kept
            };
            if end.is_none_or(|(best, _)| worth.beats(&best)) {
                end = Some((worth, (s, k)));
            }
        }
    }
    let (worth, last) = end?;
    let mut through = vec![last];
    while let Some(previous) = best[through[through.len() - 1].0][through[through.len() - 1].1].1 {
        through.push(previous);
    }
    through.reverse();
    Some(Chain {
        q: along(&through, at_s, q),
        through,
        worth,
    })
}

/// How long each moment stands for: half the way to the one before it and to the one after. A
/// moment that is alone stands for a second.
fn lasts(at_s: &[f64]) -> Vec<f64> {
    if at_s.len() == 1 {
        return vec![1.0];
    }
    (0..at_s.len())
        .map(|s| 0.5 * (at_s[(s + 1).min(at_s.len() - 1)] - at_s[s.saturating_sub(1)]))
        .collect()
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

fn along(through: &[(usize, usize)], at_s: &[f64], q: &[Vec<Vec<f64>>]) -> Vec<Vec<f64>> {
    let (Some(&first), Some(&last)) = (through.first(), through.last()) else {
        return Vec::new();
    };
    let mut next = 0;
    (0..at_s.len())
        .map(|s| {
            while next < through.len() && through[next].0 < s {
                next += 1;
            }
            if s <= first.0 {
                return q[first.0][first.1].clone();
            }
            if s >= last.0 {
                return q[last.0][last.1].clone();
            }
            let (a, b) = (through[next - 1], through[next]);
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
mod tests {
    use super::*;

    /// `ways[k][s]`: one joint's position along way `k`.
    fn states(ways: &[Vec<f64>]) -> Vec<Vec<Vec<f64>>> {
        (0..ways[0].len())
            .map(|s| ways.iter().map(|way| vec![way[s]]).collect())
            .collect()
    }

    /// The chain through ways of one joint that reach their one goal or are far off it, with
    /// one speed for the joint.
    fn follow(
        at_s: &[f64],
        q: &[Vec<Vec<f64>>],
        reached: &[Vec<usize>],
        speed: Option<f64>,
    ) -> Option<Chain> {
        let off: Vec<Vec<f64>> = reached
            .iter()
            .map(|row| row.iter().map(|&r| if r > 0 { 0.0 } else { 1.0 }).collect())
            .collect();
        best_chain(Candidates {
            at_s,
            q,
            reached,
            off: &off,
            speed: &[speed],
        })
    }

    fn tenths(n: usize) -> Vec<f64> {
        (0..n).map(|s| s as f64 * 0.1).collect()
    }

    fn fastest(at_s: &[f64], q: &[Vec<f64>]) -> f64 {
        q.windows(2)
            .zip(at_s.windows(2))
            .map(|(q, at)| (q[1][0] - q[0][0]).abs() / (at[1] - at[0]))
            .fold(0.0, f64::max)
    }

    #[test]
    fn it_changes_way_where_one_ends_and_takes_the_time_that_needs() {
        // Way 0 serves the first half, way 1 the second; they are 1 rad apart.
        let q = states(&[vec![0.0; 30], vec![1.0; 30]]);
        let reached: Vec<Vec<usize>> = (0..30)
            .map(|s| if s < 15 { vec![1, 0] } else { vec![0, 1] })
            .collect();
        let at_s = tenths(30);
        let chain = follow(&at_s, &q, &reached, Some(2.5)).expect("a chain");
        // 1 rad at 2.5 rad/s is four steps, three moments of them passed over.
        assert_eq!(chain.worth.reached, 27);
        assert!(fastest(&at_s, &chain.q) <= 2.5 + 1e-6);
        // With no speed stated nothing binds: it changes at once.
        let free = follow(&at_s, &q, &reached, None).expect("a chain");
        assert_eq!(free.worth.reached, 30);
    }

    #[test]
    fn how_long_it_may_pass_over_is_a_time_not_a_count() {
        // The joint needs 1.6 s to get from one way to the other, however often it is looked at.
        for rate in [5_usize, 10, 30, 60, 200] {
            let count = 6 * rate;
            let at_s: Vec<f64> = (0..count).map(|s| s as f64 / rate as f64).collect();
            // Nothing is reached between the two ways, and nothing stands between them.
            let q: Vec<Vec<Vec<f64>>> = at_s
                .iter()
                .map(|&t| {
                    if t < 2.0 {
                        vec![vec![0.0]]
                    } else {
                        vec![vec![1.0]]
                    }
                })
                .collect();
            let chain = follow(&at_s, &q, &vec![vec![1]; count], Some(0.625)).expect("a chain");
            let share = chain.worth.reached as f64 / count as f64;
            let missed = 1.6 / 6.0;
            assert!(
                (share - (1.0 - missed)).abs() <= 1.5 / count as f64,
                "{rate} Hz: {share}"
            );
        }
    }

    #[test]
    fn it_never_reaches_less_than_one_way_kept_throughout() {
        let wave: Vec<f64> = (0..40).map(|s| (f64::from(s) * 0.1).sin()).collect();
        let other: Vec<f64> = wave.iter().map(|v| v + 2.0).collect();
        let q = states(&[wave, other]);
        let reached: Vec<Vec<usize>> = (0..40)
            .map(|s| vec![usize::from(s % 7 != 0), usize::from(s % 3 == 0)])
            .collect();
        let at_s = tenths(40);
        let chain = follow(&at_s, &q, &reached, Some(2.5)).expect("a chain");
        for way in 0..2 {
            let alone: usize = reached.iter().map(|row| row[way]).sum();
            assert!(chain.worth.reached >= alone);
        }
        assert!(fastest(&at_s, &chain.q) <= 2.5 + 1e-6);
    }

    #[test]
    fn of_two_that_reach_the_same_it_keeps_the_stiller() {
        let q = states(&[vec![0.0, 0.2, 0.0, 0.2], vec![0.1; 4]]);
        let chain = follow(&tenths(4), &q, &vec![vec![1, 1]; 4], None).expect("a chain");
        assert!(chain.through.iter().all(|&(_, k)| k == 1), "{chain:?}");
        assert!(chain.worth.cost.abs() < 1e-12);
    }

    #[test]
    fn of_two_that_miss_it_keeps_the_nearer() {
        // Standing still is the least travel, and it is not what was asked.
        let near: Vec<f64> = (0..10).map(|s| f64::from(s) * 0.05).collect();
        let q = states(&[vec![0.0; 10], near]);
        let off: Vec<Vec<f64>> = (0..10).map(|s| vec![f64::from(s) * 0.1, 0.05]).collect();
        let chain = best_chain(Candidates {
            at_s: &tenths(10),
            q: &q,
            reached: &vec![vec![0, 0]; 10],
            off: &off,
            speed: &[None],
        })
        .expect("a chain");
        assert_eq!(chain.through.last(), Some(&(9, 1)));
    }

    #[test]
    fn nothing_to_follow_is_no_chain() {
        assert_eq!(follow(&[], &[], &[], None), None);
    }
}
