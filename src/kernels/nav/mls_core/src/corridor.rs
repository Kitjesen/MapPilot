#[cfg(test)]
use std::collections::HashSet;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct OrderedF32(pub(crate) f32);

impl Eq for OrderedF32 {}

impl Ord for OrderedF32 {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0.total_cmp(&other.0)
    }
}

impl PartialOrd for OrderedF32 {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

/// Exact monotonic min-priority queue for non-negative finite `f32` keys.
/// For `x >= 0.0`, IEEE-754 `to_bits()` preserves exact total order, giving
/// O(1) push and amortized O(1) pop with zero heap sift-down cache misses.
pub(crate) struct RadixMinHeap {
    last: u32,
    len: usize,
    non_empty: u64,
    buckets: [Vec<(u32, u32)>; 33],
}

impl RadixMinHeap {
    pub(crate) fn new() -> Self {
        Self {
            last: 0,
            len: 0,
            non_empty: 0,
            buckets: std::array::from_fn(|_| Vec::new()),
        }
    }

    #[inline]
    pub(crate) fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    fn bucket_of(key: u32, last: u32) -> usize {
        let diff = key ^ last;
        if diff == 0 {
            0
        } else {
            32 - diff.leading_zeros() as usize
        }
    }

    #[inline]
    pub(crate) fn push(&mut self, cost: f32, value: u32) {
        debug_assert!(cost >= 0.0 && cost.is_finite());
        let key = if cost == 0.0 { 0 } else { cost.to_bits() };
        debug_assert!(key >= self.last);
        let b = Self::bucket_of(key, self.last);
        self.buckets[b].push((key, value));
        self.non_empty |= 1u64 << b;
        self.len += 1;
    }

    #[inline]
    pub(crate) fn pop(&mut self) -> Option<(f32, u32)> {
        if self.len == 0 {
            return None;
        }
        if self.buckets[0].is_empty() {
            let b = (self.non_empty & !1u64).trailing_zeros() as usize;
            self.non_empty &= !(1u64 << b);
            let min_key = self.buckets[b].iter().map(|&(k, _)| k).min().unwrap();
            self.last = min_key;
            let mut pulled = std::mem::take(&mut self.buckets[b]);
            for (k, v) in pulled.drain(..) {
                let nb = Self::bucket_of(k, self.last);
                self.buckets[nb].push((k, v));
                self.non_empty |= 1u64 << nb;
            }
            self.buckets[b] = pulled;
        }
        self.len -= 1;
        let (k, v) = self.buckets[0].pop().unwrap();
        if self.buckets[0].is_empty() {
            self.non_empty &= !1u64;
        }
        Some((f32::from_bits(k), v))
    }
}

/// Exact monotonic min-priority queue for A* carrying `(f_bound, g_cost, node_id)`.
/// Keys on IEEE-754 `f_bound.to_bits()` (monotone for `f >= 0`), clamping sub-ULP
/// `sqrt()` dips to `last` and using a `u64` occupancy mask for O(1) `tzcnt` lookup.
pub(crate) struct RadixAStarHeap {
    last: u32,
    len: usize,
    non_empty: u64,
    buckets: [Vec<(u32, f32, u32)>; 33],
}

impl RadixAStarHeap {
    pub(crate) fn new() -> Self {
        Self {
            last: 0,
            len: 0,
            non_empty: 0,
            buckets: std::array::from_fn(|_| Vec::new()),
        }
    }

    #[inline]
    pub(crate) fn clear(&mut self) {
        let mut mask = self.non_empty;
        while mask != 0 {
            let b = mask.trailing_zeros() as usize;
            self.buckets[b].clear();
            mask &= mask - 1;
        }
        self.non_empty = 0;
        self.last = 0;
        self.len = 0;
    }

    #[inline]
    pub(crate) fn is_empty(&self) -> bool {
        self.len == 0
    }

    #[inline]
    pub(crate) fn len(&self) -> usize {
        self.len
    }

    #[inline(always)]
    fn bucket_of(key: u32, last: u32) -> usize {
        let diff = key ^ last;
        if diff == 0 {
            0
        } else {
            32 - diff.leading_zeros() as usize
        }
    }

    #[inline]
    pub(crate) fn push(&mut self, bound: f32, cost: f32, node: u32) {
        let raw = if bound <= 0.0 { 0u32 } else { bound.to_bits() };
        let key = raw.max(self.last);
        let b = Self::bucket_of(key, self.last);
        self.buckets[b].push((key, cost, node));
        self.non_empty |= 1u64 << b;
        self.len += 1;
    }

    #[cold]
    #[inline(never)]
    fn pull_next_bucket(&mut self) -> (u32, f32, u32) {
        let b = (self.non_empty >> 1).trailing_zeros() as usize + 1;
        self.non_empty &= !(1u64 << b);
        if self.buckets[b].len() == 1 {
            let entry = self.buckets[b].pop().unwrap();
            self.last = entry.0;
            return entry;
        }
        let mut min_key = u32::MAX;
        for &(k, _, _) in &self.buckets[b] {
            if k < min_key {
                min_key = k;
            }
        }
        self.last = min_key;
        let mut pulled = std::mem::take(&mut self.buckets[b]);
        let mut mask = self.non_empty;
        for (k, g, n) in pulled.drain(..).rev() {
            let nb = Self::bucket_of(k, min_key);
            self.buckets[nb].push((k, g, n));
            mask |= 1u64 << nb;
        }
        self.buckets[b] = pulled;
        self.non_empty = mask;
        self.pop_bucket0()
    }

    #[inline(always)]
    fn pop_bucket0(&mut self) -> (u32, f32, u32) {
        let b0 = &mut self.buckets[0];
        let entry = if b0.len() == 1 {
            b0.pop().unwrap()
        } else {
            let mut best_i = 0usize;
            for i in 1..b0.len() {
                if (b0[i].1, b0[i].2) < (b0[best_i].1, b0[best_i].2) {
                    best_i = i;
                }
            }
            b0.swap_remove(best_i)
        };
        if b0.is_empty() {
            self.non_empty &= !1u64;
        }
        entry
    }

    #[inline]
    pub(crate) fn pop(&mut self) -> Option<(f32, f32, u32)> {
        if self.len == 0 {
            return None;
        }
        self.len -= 1;
        let (k, g, n) = if !self.buckets[0].is_empty() {
            self.pop_bucket0()
        } else {
            self.pull_next_bucket()
        };
        Some((f32::from_bits(k), g, n))
    }
}

#[cfg(test)]
pub(crate) fn chain_to_source(
    current: usize,
    predecessor: &[usize],
    sources: &HashSet<usize>,
) -> Vec<usize> {
    let mut chain = Vec::new();
    let mut cursor = current;
    chain.push(cursor);
    while !sources.contains(&cursor) {
        let next = predecessor[cursor];
        if next == usize::MAX || next == cursor {
            break;
        }
        cursor = next;
        chain.push(cursor);
    }
    chain
}

#[cfg(test)]
mod tests {
    use super::{chain_to_source, OrderedF32};
    use std::cmp::Reverse;
    use std::collections::{BinaryHeap, HashSet};

    #[test]
    fn source_chains() {
        let predecessor = [usize::MAX, 0, 1, 2, 4, usize::MAX, 5, usize::MAX];
        let sources = HashSet::from([0, 5]);
        let expected = [
            vec![0],
            vec![1, 0],
            vec![2, 1, 0],
            vec![3, 2, 1, 0],
            vec![4],
            vec![5],
            vec![6, 5],
            vec![7],
        ];
        for (current, expected) in expected.into_iter().enumerate() {
            assert_eq!(chain_to_source(current, &predecessor, &sources), expected);
        }
    }

    #[test]
    fn ordered_cost_is_a_min_heap_key() {
        let mut queue = BinaryHeap::<Reverse<(OrderedF32, usize)>>::new();
        queue.push(Reverse((OrderedF32(2.0), 2)));
        queue.push(Reverse((OrderedF32(1.0), 1)));
        assert_eq!(queue.pop().unwrap().0 .0 .0, 1.0);
    }

    #[test]
    fn radix_min_heap_pops_non_decreasing() {
        let mut heap = super::RadixMinHeap::new();
        for (i, &c) in [
            0.0_f32,
            -0.0,
            2.5,
            1.0,
            std::f32::consts::SQRT_2,
            0.0,
            10.0,
            1.0,
        ]
        .iter()
        .enumerate()
        {
            heap.push(c, i as u32);
        }
        let mut prev = 0.0_f32;
        let mut popped = Vec::new();
        while let Some((cost, id)) = heap.pop() {
            assert!(cost >= prev, "non-monotonic pop: {cost} < {prev}");
            prev = cost;
            popped.push((cost, id));
            if id == 3 {
                heap.push(cost + 0.5, 99);
                heap.push(cost + 3.25, 100);
            }
        }
        assert_eq!(popped.len(), 10);
    }

    #[test]
    fn radix_astar_heap_monotonic_and_reusable() {
        let mut heap = super::RadixAStarHeap::new();
        for round in 0..2 {
            heap.clear();
            for (i, &f) in [5.0_f32, 1.0, 2.5, 1.0, 0.0, 12.0, 2.5].iter().enumerate() {
                heap.push(f, f * 0.5, (round * 100 + i) as u32);
            }
            let mut prev = 0.0_f32;
            let mut count = 0;
            while let Some((f, g, _)) = heap.pop() {
                assert!(f >= prev, "non-monotonic pop: {f} < {prev}");
                prev = f;
                count += 1;
                if count == 2 {
                    heap.push(f - 1e-6, g, 900);
                    heap.push(f + 3.0, g + 1.0, 901);
                }
            }
            assert_eq!(count, 9);
            assert!(heap.is_empty());
        }
    }
}
