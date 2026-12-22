//! Nodes and edges. A graph describes itself through [`Graph`]; it is never
//! stored edge by edge, so graphs with millions of nodes cost nothing to set up.
use std::cmp::Ordering;
use std::collections::BinaryHeap;

pub trait Graph {
    /// Nodes are numbered from 0 up to this.
    fn nodes(&self) -> usize;
    /// Calls `edge(to, cost)` for each edge leaving `from`. Costs are never negative.
    fn edges(&self, from: usize, edge: impl FnMut(usize, f32));
    fn is_goal(&self, node: usize) -> bool;
    /// A guess at the cost still to go. It must never be too high, and must
    /// not drop by more than an edge's cost along that edge.
    fn estimate(&self, _node: usize) -> f32 {
        0.0
    }
}

/// Finds the cheapest path from any start to any goal, both ends included.
pub trait ShortestPath: Default + Send {
    fn find<G: Graph>(&mut self, graph: &G, starts: &[usize]) -> Option<(Vec<usize>, f32)>;
}

struct Entry(f32, f32, u32);
impl PartialEq for Entry {
    fn eq(&self, o: &Self) -> bool {
        self.cmp(o) == Ordering::Equal
    }
}
impl Eq for Entry {}
impl PartialOrd for Entry {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}
impl Ord for Entry {
    // Smallest estimate first; ties go to the node furthest along, then by
    // number, so results are repeatable.
    fn cmp(&self, o: &Self) -> Ordering {
        o.0.total_cmp(&self.0).then(self.1.total_cmp(&o.1)).then(o.2.cmp(&self.2))
    }
}

const NONE: u32 = u32::MAX;

/// Working memory that is reused between searches instead of being cleared.
#[derive(Default)]
struct Labels {
    cost: Vec<f32>,
    from: Vec<u32>,
    stamp: Vec<u32>,
    now: u32,
    heap: BinaryHeap<Entry>,
}

impl Labels {
    fn search<G: Graph>(&mut self, g: &G, starts: &[usize], estimate: impl Fn(usize) -> f32) -> Option<(Vec<usize>, f32)> {
        assert!(g.nodes() < NONE as usize);
        if self.cost.len() < g.nodes() || self.now == u32::MAX {
            *self = Labels { cost: vec![0.0; g.nodes()], from: vec![NONE; g.nodes()], stamp: vec![0; g.nodes()], ..Default::default() };
        }
        self.now += 1;
        self.heap.clear();
        let Labels { cost, from, stamp, now, heap } = self;
        for &s in starts {
            (cost[s], from[s], stamp[s]) = (0.0, NONE, *now);
            heap.push(Entry(estimate(s), 0.0, s as u32));
        }
        while let Some(Entry(_, c, n)) = heap.pop() {
            let k = n as usize;
            if c > cost[k] {
                continue; // a cheaper way here was found meanwhile
            }
            if g.is_goal(k) {
                let mut path = vec![k];
                let mut q = from[k];
                while q != NONE {
                    path.push(q as usize);
                    q = from[q as usize];
                }
                path.reverse();
                return Some((path, c));
            }
            g.edges(k, |to, w| {
                let nc = c + w;
                if stamp[to] != *now || nc < cost[to] {
                    (cost[to], from[to], stamp[to]) = (nc, n, *now);
                    heap.push(Entry(nc + estimate(to), nc, to as u32));
                }
            });
        }
        None
    }
}

/// Hart, Nilsson and Raphael 1968, "A Formal Basis for the Heuristic
/// Determination of Minimum Cost Paths".
#[derive(Default)]
pub struct AStar(Labels);
impl ShortestPath for AStar {
    fn find<G: Graph>(&mut self, g: &G, starts: &[usize]) -> Option<(Vec<usize>, f32)> {
        self.0.search(g, starts, |n| g.estimate(n))
    }
}

/// Dijkstra 1959. Ignores the estimate, which makes it slower but a good
/// independent check on methods that rely on one.
#[derive(Default)]
pub struct Dijkstra(Labels);
impl ShortestPath for Dijkstra {
    fn find<G: Graph>(&mut self, g: &G, starts: &[usize]) -> Option<(Vec<usize>, f32)> {
        self.0.search(g, starts, |_| 0.0)
    }
}

/// A* with a list of buckets in place of a sorted queue (Dial 1969, "Algorithm
/// 360: Shortest-path forest with topological ordering"). Nodes less than a
/// quarter of a unit of cost apart may be taken out of order, so a path can cost
/// that much more than the cheapest. On large grids it is much faster.
#[derive(Default)]
pub struct Buckets {
    cost: Vec<f32>,
    from: Vec<u32>,
    stamp: Vec<u32>,
    now: u32,
    lists: Vec<Vec<(u32, f32)>>,
}
const PER_UNIT: f32 = 4.0;
/// Everything dearer than this many lists can hold goes to one sorted queue.
const LISTS: usize = 1 << 17;

impl ShortestPath for Buckets {
    fn find<G: Graph>(&mut self, g: &G, starts: &[usize]) -> Option<(Vec<usize>, f32)> {
        assert!(g.nodes() < NONE as usize);
        if self.cost.len() < g.nodes() || self.now == u32::MAX {
            *self = Buckets { cost: vec![0.0; g.nodes()], from: vec![NONE; g.nodes()], stamp: vec![0; g.nodes()], ..Default::default() };
        }
        self.now += 1;
        self.lists.iter_mut().for_each(|l| l.clear());
        let Buckets { cost, from, stamp, now, lists } = self;
        let mut far: BinaryHeap<Entry> = BinaryHeap::new();
        let put = |lists: &mut Vec<Vec<(u32, f32)>>, far: &mut BinaryHeap<Entry>, guess: f32, c: f32, n: usize| {
            let k = (guess * PER_UNIT) as usize;
            if k >= LISTS {
                far.push(Entry(guess, c, n as u32));
                return;
            }
            if lists.len() <= k {
                lists.resize_with(k + 1, Vec::new);
            }
            lists[k].push((n as u32, c));
        };
        for &s in starts {
            (cost[s], from[s], stamp[s]) = (0.0, NONE, *now);
            put(lists, &mut far, g.estimate(s), 0.0, s);
        }
        let mut at = 0;
        loop {
            let (n, c) = loop {
                if at < lists.len() {
                    match lists[at].pop() {
                        Some(e) => break e,
                        None => at += 1,
                    }
                } else {
                    let Entry(_, c, n) = far.pop()?;
                    break (n, c);
                }
            };
            let k = n as usize;
            if c > cost[k] {
                continue; // a cheaper way here was found meanwhile
            }
            if g.is_goal(k) {
                let mut path = vec![k];
                let mut q = from[k];
                while q != NONE {
                    path.push(q as usize);
                    q = from[q as usize];
                }
                path.reverse();
                return Some((path, c));
            }
            g.edges(k, |to, w| {
                let nc = c + w;
                if stamp[to] != *now || nc < cost[to] {
                    (cost[to], from[to], stamp[to]) = (nc, n, *now);
                    // Rounding must not put a node in a list already passed.
                    put(lists, &mut far, (nc + g.estimate(to)).max(at as f32 / PER_UNIT), nc, to);
                }
            });
        }
    }
}

/// Keeps track of which things have been joined together (Tarjan 1975).
pub struct DisjointSets(Vec<usize>);
impl DisjointSets {
    pub fn new(n: usize) -> Self {
        DisjointSets((0..n).collect())
    }
    pub fn root(&mut self, mut i: usize) -> usize {
        while self.0[i] != i {
            self.0[i] = self.0[self.0[i]];
            i = self.0[i];
        }
        i
    }
    pub fn join(&mut self, a: usize, b: usize) {
        let (a, b) = (self.root(a), self.root(b));
        self.0[a] = b;
    }
    pub fn joined(&mut self, a: usize, b: usize) -> bool {
        self.root(a) == self.root(b)
    }
}

/// Edges of the shortest tree joining all points (Prim 1957).
pub fn spanning_tree(pts: &[crate::geom::P], out: &mut Vec<(crate::geom::P, crate::geom::P)>) {
    out.clear();
    if pts.is_empty() {
        return;
    }
    if let [a, b] = pts {
        out.push((*a, *b));
        return;
    }
    let mut best: Vec<(f64, usize)> = pts.iter().map(|q| (q.dist(pts[0]), 0)).collect();
    let mut inside = vec![false; pts.len()];
    inside[0] = true;
    for _ in 1..pts.len() {
        let k = (0..pts.len()).filter(|&k| !inside[k]).min_by(|&a, &b| best[a].0.total_cmp(&best[b].0)).unwrap();
        inside[k] = true;
        out.push((pts[best[k].1], pts[k]));
        for j in 0..pts.len() {
            let d = pts[j].dist(pts[k]);
            if !inside[j] && d < best[j].0 {
                best[j] = (d, k);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rng::Rng;

    /// A grid with random step costs of at least 1.
    struct Maze {
        w: usize,
        cost: Vec<f32>,
        goal: usize,
    }
    impl Graph for Maze {
        fn nodes(&self) -> usize {
            self.cost.len()
        }
        fn edges(&self, n: usize, mut edge: impl FnMut(usize, f32)) {
            let mut go = |ok: bool, to: usize| if ok { edge(to, self.cost[to]) };
            go(n % self.w > 0, n.wrapping_sub(1));
            go(n % self.w + 1 < self.w, n + 1);
            go(n >= self.w, n.wrapping_sub(self.w));
            go(n + self.w < self.cost.len(), n + self.w);
        }
        fn is_goal(&self, n: usize) -> bool {
            n == self.goal
        }
        fn estimate(&self, n: usize) -> f32 {
            ((n % self.w).abs_diff(self.goal % self.w) + (n / self.w).abs_diff(self.goal / self.w)) as f32
        }
    }

    #[test]
    fn a_star_is_as_cheap_as_dijkstra() {
        let mut rng = Rng::new(7);
        let (mut a, mut d) = (AStar::default(), Dijkstra::default());
        for _ in 0..200 {
            let w = 5 + rng.below(30);
            let cost = (0..w * w).map(|_| 1.0 + rng.below(8) as f32).collect();
            let m = Maze { w, cost, goal: rng.below(w * w) };
            let s = [rng.below(w * w), rng.below(w * w)];
            let (p, c) = a.find(&m, &s).unwrap();
            assert_eq!(c, d.find(&m, &s).unwrap().1);
            assert!(s.contains(&p[0]) && *p.last().unwrap() == m.goal);
            assert_eq!(c, p[1..].iter().map(|&n| m.cost[n]).sum::<f32>());
        }
    }

    #[test]
    fn buckets_are_almost_as_cheap() {
        let mut rng = Rng::new(9);
        let (mut a, mut d) = (Buckets::default(), Dijkstra::default());
        // Costs of 3000 a step run past the lists and into the sorted queue.
        for dear in [8, 3000].repeat(100) {
            let w = 5 + rng.below(30);
            let cost = (0..w * w).map(|_| 1.0 + rng.below(dear) as f32 + rng.f() as f32).collect();
            let m = Maze { w, cost, goal: rng.below(w * w) };
            let s = [rng.below(w * w), rng.below(w * w)];
            let (p, c) = a.find(&m, &s).unwrap();
            let best = d.find(&m, &s).unwrap().1;
            assert!(c >= best * 0.9999 && c <= best * 1.0001 + 0.25, "{c} {best}");
            assert!(s.contains(&p[0]) && *p.last().unwrap() == m.goal);
        }
    }

    #[test]
    fn spanning_tree_is_shortest() {
        use crate::geom::p;
        let mut t = vec![];
        spanning_tree(&[p(0., 0.), p(3., 0.), p(1., 0.), p(3., 1.)], &mut t);
        assert_eq!(t.iter().map(|(a, b)| a.dist(*b)).sum::<f64>(), 4.0);
    }
}
