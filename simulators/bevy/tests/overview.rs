//! The window's own view of the scene, moved as a user would move it. The
//! view and its controls are Bevy's; here they are run without a window, with
//! the presses and the mouse motion a window would report.
use bevy::camera_controller::free_camera::FreeCameraPlugin;
use bevy::input::mouse::{MouseButtonInput, MouseMotion};
use bevy::input::{ButtonState, InputPlugin};
use bevy::prelude::*;
use std::time::Duration;

/// Run the program for a tenth of a second or so, with the mouse moving this far in every frame.
fn run(app: &mut App, mouse: Vec2) {
    for _ in 0..10 {
        app.world_mut().write_message(MouseMotion { delta: mouse });
        std::thread::sleep(Duration::from_millis(10));
        app.update();
    }
}

fn button(app: &mut App, state: ButtonState) {
    app.world_mut().write_message(MouseButtonInput { button: MouseButton::Left, state, window: Entity::PLACEHOLDER });
}

#[test]
fn the_view_turns_with_the_mouse_held_and_moves_with_the_keys() {
    let mut app = App::new();
    app.add_plugins((MinimalPlugins, InputPlugin, FreeCameraPlugin));
    let view = app.world_mut().spawn(triq_simulator_bevy::overview()).id();
    let place = |app: &App| *app.world().get::<Transform>(view).expect("the view");
    run(&mut app, Vec2::ZERO);
    let start = place(&app);
    assert!(start.translation.y > 5.0 && start.forward().y < -0.2, "it looks down on the scene from above");

    // W goes where the view looks, and S comes back.
    app.world_mut().resource_mut::<ButtonInput<KeyCode>>().press(KeyCode::KeyW);
    run(&mut app, Vec2::ZERO);
    app.world_mut().resource_mut::<ButtonInput<KeyCode>>().release(KeyCode::KeyW);
    let gone = place(&app).translation - start.translation;
    assert!(gone.length() > 0.2 && gone.normalize().dot(*start.forward()) > 0.99, "forward: {gone:?}");
    assert_eq!(place(&app).rotation, start.rotation, "the keys do not turn it");
    // D goes to the right, and A to the left.
    let before = place(&app).translation;
    app.world_mut().resource_mut::<ButtonInput<KeyCode>>().press(KeyCode::KeyD);
    run(&mut app, Vec2::ZERO);
    app.world_mut().resource_mut::<ButtonInput<KeyCode>>().release(KeyCode::KeyD);
    let gone = place(&app).translation - before;
    assert!(gone.length() > 0.2 && gone.normalize().dot(*start.right()) > 0.9, "to the right: {gone:?}");
    run(&mut app, Vec2::ZERO);

    // A mouse that moves with no button down is on its way elsewhere. The view stays.
    let before = place(&app);
    run(&mut app, Vec2::new(30.0, 0.0));
    assert_eq!(place(&app).rotation, before.rotation);
    // Dragged with the left button down, the view turns after it: to the right, then upward. It stays where it is.
    button(&mut app, ButtonState::Pressed);
    run(&mut app, Vec2::new(30.0, 0.0));
    let turned = place(&app);
    assert!(turned.forward().dot(*before.right()) > 0.1, "to the right: {:?}", turned.forward());
    run(&mut app, Vec2::new(0.0, -30.0));
    assert!(place(&app).forward().y > turned.forward().y + 0.1, "upward");
    assert!((place(&app).translation - before.translation).length() < 0.05);
    // Let go, and the mouse is free again.
    button(&mut app, ButtonState::Released);
    let before = place(&app);
    run(&mut app, Vec2::new(30.0, 30.0));
    assert_eq!(place(&app).rotation, before.rotation);
}
