//! A body drawn from how something moves: the list a physics world would send of it, with one
//! body in it, made from a motion, whether that is a body's own state or an estimator's estimate.
use triq_algorithm_viewpoints::{Shown, ShownSettings};
use triq_message_types::{Motion, shapes};

#[test]
fn a_motion_is_shown_as_one_body_of_its_name_shape_and_size_where_the_motion_is() {
    let settings = ShownSettings { name: "estimate".into(), shape: "fixed_wing".into(), size: 2.5 };
    let shown = Shown::new(settings).unwrap();
    let motion = Motion { time: 7.5, position: [1.0, 2.0, -3.0], attitude: [0.0, 0.0, 0.6, 0.8], ..Motion::ORIGIN };
    let (body, world) = shown.body(&motion).unwrap();
    assert_eq!((body.name(), body.shape, body.size), ("estimate", shapes::FIXED_WING, 2.5));
    assert_eq!((body.position, body.attitude, world.time), ([1.0, 2.0, -3.0], [0.0, 0.0, 0.6, 0.8], 7.5));
    // By default it is a multirotor as large as the reference one is drawn, 1.0655 m, called
    // `shown`.
    let (body, _) = Shown::new(ShownSettings::default()).unwrap().body(&Motion::ORIGIN).unwrap();
    assert_eq!((body.name(), body.shape), ("shown", shapes::MULTIROTOR));
    assert!((f64::from(body.size) - 1.0655).abs() < 1e-4, "{}", body.size);
    // A motion that is not all numbers is not a body.
    let broken = Motion { position: [f64::NAN, 0.0, 0.0], ..Motion::ORIGIN };
    assert!(shown.body(&broken).is_err());
}

#[test]
fn every_shape_a_world_draws_has_a_name_and_settings_that_show_nothing_are_refused() {
    let shape = |name: &str| {
        let settings = ShownSettings { shape: name.into(), ..ShownSettings::default() };
        Shown::new(settings).map(|shown| shown.body(&Motion::ORIGIN).unwrap().0.shape)
    };
    assert_eq!(shape("ball"), Ok(shapes::BALL));
    assert_eq!(shape("box"), Ok(shapes::BOX));
    assert_eq!(shape("unicycle"), Ok(shapes::UNICYCLE));
    assert_eq!(shape("multirotor"), Ok(shapes::MULTIROTOR));
    assert_eq!(shape("fixed_wing"), Ok(shapes::FIXED_WING));
    assert!(shape("zeppelin").unwrap_err().contains("zeppelin"));
    let refused = |settings: ShownSettings| Shown::new(settings).map(|_| ()).expect_err("refused");
    assert!(refused(ShownSettings { size: 0.0, ..ShownSettings::default() }).contains("size"));
    assert!(refused(ShownSettings { name: String::new(), ..ShownSettings::default() }).contains("name"));
    assert!(refused(ShownSettings { name: "x".repeat(33), ..ShownSettings::default() }).contains("32"));
}
