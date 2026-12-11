//! The committed benchmark decks say their own order and pattern in their header (#103). These
//! keep the numbers in the header true: a deck edited without its header fails here.

use std::collections::BTreeMap;

use general_mna::build_system;
use general_spice_core::dialect::Dialect;

#[test]
fn the_shielded_line_is_the_order_and_pattern_its_header_states() {
    let source = std::fs::read_to_string("benches/shielded_line_100.cir").unwrap();
    let system = build_system(&source, Dialect::Ngspice).unwrap().mna;
    assert_eq!(system.order(), 304);
    assert_eq!(
        system.unknowns()[0],
        "V(shield)",
        "the shield must be the first unknown"
    );

    let numeric = system.evaluate(&BTreeMap::new()).unwrap();
    let n = system.order();
    let dt = 1e-9;
    let stamped = |r: usize, c: usize| {
        numeric.a.as_slice()[r * n + c] + numeric.k.as_slice()[r * n + c] / dt != 0.0
    };
    let nonzeros = (0..n)
        .flat_map(|r| (0..n).map(move |c| (r, c)))
        .filter(|&(r, c)| stamped(r, c))
        .count();
    assert_eq!(nonzeros, 1109);
    assert_eq!((0..n).filter(|&c| stamped(0, c)).count(), 102);
    assert_eq!((0..n).filter(|&r| stamped(r, 0)).count(), 102);
    let widest_other = (1..n)
        .map(|r| (0..n).filter(|&c| stamped(r, c)).count())
        .max()
        .unwrap();
    assert!(widest_other <= 5, "{widest_other}");
}
