//! One stable sort for the whole program. `slice::sort_by` is compiled anew for every closure, about 4 KB each time.

use std::cmp::Ordering;

/// Up to this many items are sorted in place, one by one.
const FEW: usize = 16;

/// Sort `items` by `cmp`, keeping equal ones in their order, as `slice::sort_by` does.
pub fn sort_items<T>(items: &mut [T], cmp: impl Fn(&T, &T) -> Ordering) {
    if items.len() <= FEW {
        for i in 1..items.len() {
            let mut k = i;
            while k > 0 && cmp(&items[k], &items[k - 1]) == Ordering::Less {
                items.swap(k, k - 1);
                k -= 1;
            }
        }
        return;
    }
    let mut from = sorted_places(items.len(), &|a, b| cmp(&items[a], &items[b]));
    // Follow each round of moves, marking the places that are done.
    for start in 0..items.len() {
        let mut to = start;
        while from[to] != start {
            let next = std::mem::replace(&mut from[to], to);
            items.swap(to, next);
            to = next;
        }
        from[to] = to;
    }
}

#[inline(never)]
fn sorted_places(n: usize, cmp: &dyn Fn(usize, usize) -> Ordering) -> Vec<usize> {
    let mut places: Vec<usize> = (0..n).collect();
    places.sort_by(|&a, &b| cmp(a, b));
    places
}

/// Sort numbers from low to high.
#[inline(never)]
pub fn sort_numbers(numbers: &mut [f64]) {
    sort_items(numbers, f64::total_cmp);
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn it_sorts_as_the_standard_sort_does() {
        let mut seed = 1u64;
        for n in (0..40).chain([100, 1000]) {
            for spread in [1, 3, 50, 100_000] {
                let items: Vec<(u64, usize)> = (0..n)
                    .map(|i| {
                        seed = seed.wrapping_mul(6_364_136_223_846_793_005).wrapping_add(1_442_695_040_888_963_407);
                        ((seed >> 33) % spread, i)
                    })
                    .collect();
                let (mut ours, mut std) = (items.clone(), items);
                sort_items(&mut ours, |a, b| a.0.cmp(&b.0));
                std.sort_by(|a, b| a.0.cmp(&b.0));
                assert_eq!(ours, std, "{n} items");
            }
        }
        let mut numbers = [2.0, -0.0, f64::INFINITY, 0.0, -3.5];
        sort_numbers(&mut numbers);
        assert_eq!(numbers, [-3.5, -0.0, 0.0, 2.0, f64::INFINITY]);
    }
}
