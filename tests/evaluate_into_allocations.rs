//! #94's first done-when item, asserted rather than argued: a step the evaluation cache answers
//! allocates nothing when it is written into the caller's buffers.
//!
//! A test binary of its own because it replaces the global allocator. The count is
//! thread-local, not global: `cargo test` runs tests on several threads, and the harness itself
//! allocates on its own, so a process-wide count would measure the neighbours too.

use std::alloc::{GlobalAlloc, Layout, System};
use std::cell::Cell;
use std::collections::BTreeMap;

use general_mna::{parse_and_flatten, EvaluationCache, MnaBuilder, MnaSystem, NumericMnaSystem};
use general_spice_core::Dialect;

struct Counting;

thread_local! {
    // `const`-initialized and without a destructor, so reaching it from inside the allocator
    // neither allocates nor registers anything.
    static ALLOCATIONS: Cell<usize> = const { Cell::new(0) };
}

fn count() {
    // `try_with`: during thread teardown the slot may be gone, and an allocation then is not
    // one a test is measuring.
    let _ = ALLOCATIONS.try_with(|count| count.set(count.get() + 1));
}

// SAFETY: every method forwards to `System` unchanged; the only addition is a counter update,
// which neither allocates nor unwinds.
unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        count();
        unsafe { System.alloc(layout) }
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        count();
        unsafe { System.alloc_zeroed(layout) }
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        count();
        unsafe { System.realloc(ptr, layout, new_size) }
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[global_allocator]
static ALLOCATOR: Counting = Counting;

/// The allocations `run` makes on this thread.
fn allocations_of(run: impl FnOnce()) -> usize {
    let before = ALLOCATIONS.with(Cell::get);
    run();
    ALLOCATIONS.with(Cell::get) - before
}

/// `legs` half-bridge legs on one bus, each a switch and a freewheel diode (two `D` devices,
/// whose `{name}_G` and `{name}_Ioff` symbols are what a stepping caller supplies) into an RL
/// branch to a shared star point. The order grows with `legs`, which is what lets the test say
/// "nothing proportional to the order" rather than "nothing on one deck".
fn bridge(legs: usize) -> MnaSystem {
    let mut source = String::from(".param rload=2\nVDC vdc 0 400\n");
    for leg in 0..legs {
        source.push_str(&format!(
            "DS{leg} vdc n{leg} dmodel\nDF{leg} 0 n{leg} dmodel\n\
             L{leg} n{leg} s{leg} 500e-6\nR{leg} s{leg} star {{rload}}\n"
        ));
    }
    source.push_str("RSTAR star 0 0.5\n");
    let statements = parse_and_flatten(&source, Dialect::Ngspice).unwrap();
    MnaBuilder::new(Dialect::Ngspice)
        .build_statements(&statements)
        .unwrap()
}

/// What a stepping caller hands in: each device's conductance and Norton current, spelled the
/// way the builder spells them -- `_Ioff` in mixed case, which is not the canonical spelling.
fn values(legs: usize, ioff: f64) -> BTreeMap<String, f64> {
    let mut values = BTreeMap::new();
    for leg in 0..legs {
        for device in ["DS", "DF"] {
            values.insert(format!("{device}{leg}_G"), 1e-9);
            values.insert(format!("{device}{leg}_Ioff"), ioff);
        }
    }
    values
}

#[test]
fn a_step_the_cache_answers_allocates_nothing() {
    for legs in [1, 3, 12] {
        let system = bridge(legs);
        let step = values(legs, 0.0);
        let mut cache = EvaluationCache::new(&system);
        let mut out = NumericMnaSystem::default();
        let mut u = Vec::new();

        // The first call sizes the buffers and fills the cache; that one may allocate.
        system
            .evaluate_cached_into(&step, &mut cache, &mut out)
            .unwrap();
        system
            .evaluate_u_cached_into(&step, &mut cache, &mut u)
            .unwrap();

        let cached = allocations_of(|| {
            system
                .evaluate_cached_into(&step, &mut cache, &mut out)
                .unwrap();
        });
        assert_eq!(
            cached,
            0,
            "a cached step of order {} allocated {cached} times",
            system.unknowns().len()
        );
        assert_eq!(cache.reuses(), 1, "the step measured was not a cached one");

        // The borrowed form (#117): nothing at all on a hit, on a cache of its own.
        let mut view_cache = EvaluationCache::new(&system);
        system.evaluate_cached_view(&step, &mut view_cache).unwrap();
        let viewed = allocations_of(|| {
            system.evaluate_cached_view(&step, &mut view_cache).unwrap();
        });
        assert_eq!(
            viewed,
            0,
            "a cached view of order {} allocated {viewed} times",
            system.unknowns().len()
        );
        assert_eq!(
            view_cache.reuses(),
            1,
            "the view measured was not a cached one"
        );

        let sources = allocations_of(|| {
            system
                .evaluate_u_cached_into(&step, &mut cache, &mut u)
                .unwrap();
        });
        assert_eq!(
            sources,
            0,
            "evaluate_u_cached_into of order {} allocated {sources} times",
            system.unknowns().len()
        );

        // The control: the owned form of the same cached step does allocate, and more as the
        // order grows -- so the zero above is the `_into` form's doing, and a counter that
        // counts nothing would fail here instead of passing there.
        let owned = allocations_of(|| {
            system.evaluate_cached(&step, &mut cache).unwrap();
        });
        assert!(
            owned >= 4,
            "the owned cached step of order {} allocated only {owned} times: is the counter live?",
            system.unknowns().len()
        );
    }
}

#[test]
fn a_step_whose_component_values_are_unchanged_but_whose_sources_moved_allocates_nothing_new() {
    // The common transient step in a run whose values map changes: a Norton current moved, so
    // the symbol table is rebuilt -- that is a fresh map, and allowed to allocate -- but `A`,
    // `K` and the names are still not copied into anything new. What is bounded is that the
    // rebuild is the only thing that allocates: no more than the owned path's environment
    // build, and nothing for the outputs.
    let legs = 12;
    let system = bridge(legs);
    let mut cache = EvaluationCache::new(&system);
    let mut out = NumericMnaSystem::default();
    system
        .evaluate_cached_into(&values(legs, 0.0), &mut cache, &mut out)
        .unwrap();

    let moved = values(legs, 0.25);
    let into = allocations_of(|| {
        system
            .evaluate_cached_into(&moved, &mut cache, &mut out)
            .unwrap();
    });
    let owned = allocations_of(|| {
        system
            .evaluate_cached(&values(legs, 0.5), &mut cache)
            .unwrap();
    });
    assert_eq!(cache.rebuilds(), 1, "a source change rebuilt A and K");
    assert!(
        into < owned,
        "writing into the caller's buffers allocated {into} times, the owned form {owned}"
    );
}
