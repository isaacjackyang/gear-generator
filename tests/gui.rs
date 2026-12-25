//! Drives the real GUI without opening a window (egui_kittest).

use eframe::egui;
use egui_kittest::kittest::{NodeT, Queryable};
use egui_kittest::Harness;
use gear_gen::gui::{App, Options};
use gear_gen::params::*;
use std::time::{Duration, Instant};

fn open(size: [f32; 2], spec: Option<GearSpec>) -> Harness<'static, App> {
    let mut h = Harness::builder()
        .with_size(size)
        .with_theme(egui::Theme::Light)
        .build_eframe(|cc| App::new(&cc.egui_ctx, Options { spec, screenshot: None }));
    settle(&mut h);
    h
}

/// Runs frames until the model for the current parameters is on screen.
fn settle(h: &mut Harness<'static, App>) {
    let t0 = Instant::now();
    h.run_steps(3);
    while !h.state().settled() {
        assert!(t0.elapsed() < Duration::from_secs(60), "model build did not finish");
        std::thread::sleep(Duration::from_millis(15));
        h.step();
    }
    // also checks that every widget has an accessible name
    h.run();
}

/// Clicks the button, radio button or checkbox with this label.
fn click(h: &mut Harness<'static, App>, label: &str) {
    let find = |h: &Harness<'static, App>, scroll: bool| {
        let n = h.get_all_by_label(label).find(|n| n.accesskit_node().role() != egui::accesskit::Role::Label);
        let n = n.unwrap_or_else(|| panic!("{label} is not a button"));
        if scroll { n.scroll_to_me() } else { n.click() }
    };
    find(h, true);
    settle(h);
    h.run_steps(30);
    find(h, false);
    settle(h);
    assert_eq!(h.state().error(), None, "after clicking {label}");
}

/// Enters a number into the (last) input with this label.
fn enter(h: &mut Harness<'static, App>, label: &str, value: f64) {
    let n = h.get_all_by_label(label).filter(|n| n.accesskit_node().role() == egui::accesskit::Role::SpinButton).last();
    n.unwrap_or_else(|| panic!("{label} is not an input")).set_value_accesskit(value);
    settle(h);
}

fn sizing(h: &Harness<'static, App>) -> Sizing {
    h.state().spec().assembly.sizing().unwrap().clone()
}

/// Teeth and profile shifts of the gears as entered.
fn entered(h: &Harness<'static, App>) -> Vec<(u32, f64)> {
    h.state().spec().assembly.clone().main_gears_mut().into_iter().map(|g| (*g.0, *g.1)).collect()
}

/// The kinds whose teeth can be spur, helical or herringbone.
const WITH_TOOTH_TYPES: [AssemblyKind; 5] =
    [AssemblyKind::Single, AssemblyKind::Pair, AssemblyKind::Internal, AssemblyKind::Planetary, AssemblyKind::RackPinion];

fn common(h: &Harness<'static, App>) -> Common {
    h.state().spec().common.clone()
}

fn gear(h: &Harness<'static, App>) -> GearPart {
    match &h.state().spec().assembly {
        Assembly::Single { gear } => gear.clone(),
        a => panic!("not a single gear: {a:?}"),
    }
}

// ---------------------------------------------------------------------------
// Pictures of the window, for checking the layout by eye:
// `cargo test --release --test gui pictures -- --ignored` writes them to target/gui/.

fn save(h: &mut Harness<'static, App>, name: &str) {
    std::fs::create_dir_all("target/gui").unwrap();
    h.render().unwrap().save(format!("target/gui/{name}.png")).unwrap();
}

fn open_kind(k: AssemblyKind) -> Harness<'static, App> {
    let mut h = open([1480.0, 920.0], None);
    click(&mut h, k.label_zh());
    h
}

#[test]
#[ignore]
fn pictures_of_all_types() {
    for k in AssemblyKind::ALL {
        let mut h = open_kind(k);
        save(&mut h, k.key());
        if h.state().spec().assembly.sizing().is_some() {
            click(&mut h, "中心距模式");
            save(&mut h, &format!("{}_distance", k.key()));
            click(&mut h, "自訂齒數");
            save(&mut h, &format!("{}_distance_teeth", k.key()));
            click(&mut h, "齒數模式");
        }
        if WITH_TOOTH_TYPES.contains(&k) {
            click(&mut h, "人字齒輪");
            save(&mut h, &format!("{}_herringbone", k.key()));
        }
    }
    let mut h = open([1100.0, 680.0], None);
    click(&mut h, "斜齒輪");
    save(&mut h, "small_window");
    let mut h = open([1480.0, 920.0], None);
    click(&mut h, "AI agent…");
    save(&mut h, "agent");
}

#[test]
#[ignore]
fn pictures_of_gears() {
    // every option of one gear
    let mut h = open([1480.0, 920.0], None);
    for label in ["斜齒輪", "六角形", "右肩部", "兩側", "2 孔", "左面導角", "右面導角", "整圈齒形"] {
        click(&mut h, label);
    }
    save(&mut h, "tour_single");
    // center distance and own thickness
    let mut h = open_kind(AssemblyKind::Pair);
    click(&mut h, "斜齒輪");
    click(&mut h, "中心距模式");
    enter(&mut h, "中心距 a", 50.0);
    enter(&mut h, "減速比 i", 2.5);
    click(&mut h, "同共用");
    enter(&mut h, "厚度 b", 14.0);
    click(&mut h, "大齒輪 (從動)");
    for label in ["方形", "右肩部", "徑向止付螺絲孔"] {
        click(&mut h, label);
    }
    save(&mut h, "tour_pair");
    let mut h = open_kind(AssemblyKind::Internal);
    for label in ["人字齒輪", "中心距模式", "自訂齒數", "內齒輪"] {
        click(&mut h, label);
    }
    enter(&mut h, "中心距 a", 28.5);
    save(&mut h, "tour_internal");
    let mut h = open_kind(AssemblyKind::Planetary);
    click(&mut h, "人字齒輪");
    enter(&mut h, "太陽輪齒數 z1", 21.0);
    enter(&mut h, "行星輪數量 N", 4.0);
    click(&mut h, "左肩部");
    click(&mut h, "徑向止付螺絲孔");
    save(&mut h, "tour_planetary");
}

#[test]
#[ignore]
fn pictures_of_racks() {
    let mut h = open_kind(AssemblyKind::RackPinion);
    click(&mut h, "齒條");
    save(&mut h, "rack");
    for label in ["斜齒輪", "左面導角", "右面導角", "左側肩部", "右側凹入", "總高 H 自動"] {
        click(&mut h, label);
    }
    enter(&mut h, "總高 H", 16.0);
    enter(&mut h, "高度 H1", 4.0);
    enter(&mut h, "凸出 W1", 5.0);
    save(&mut h, "tour_rack");
    click(&mut h, "自訂長度");
    enter(&mut h, "自訂長度", 480.0);
    click(&mut h, "整圈齒形");
    save(&mut h, "tour_rack_long");
}

#[test]
#[ignore]
fn pictures_of_carriers_and_shafts() {
    let mut h = open_kind(AssemblyKind::Planetary);
    click(&mut h, "行星架");
    save(&mut h, "carrier_off");
    for label in ["產生行星架", "中心孔", "六角形", "輸出軸加一段"] {
        click(&mut h, label);
    }
    save(&mut h, "tour_carrier");
    for label in ["孔", "行星輪左側", "圓形", "貫穿"] {
        click(&mut h, label);
    }
    save(&mut h, "carrier_holes_left");
    click(&mut h, "太陽輪");
    for label in ["右軸", "右軸加一段", "左軸", "貫穿"] {
        click(&mut h, label);
    }
    save(&mut h, "tour_sun_shaft");
    h.get_by_label("左軸第 1 段直徑").focus();
    h.run_steps(5);
    save(&mut h, "shaft_marked");
    // a gear with many sections in a small window
    let mut h = open([1100.0, 680.0], None);
    click(&mut h, "右軸");
    for _ in 0..4 {
        click(&mut h, "右軸加一段");
    }
    save(&mut h, "shaft_many");
}

#[test]
#[ignore]
fn pictures_of_worms() {
    let mut h = open_kind(AssemblyKind::Worm);
    click(&mut h, "蝸輪 (從動)");
    save(&mut h, "worm_wheel");
    enter(&mut h, "蝸桿頭數 z1", 3.0);
    enter(&mut h, "蝸輪齒數 z2", 40.0);
    for label in ["左旋", "左面導角", "右面導角", "右肩部", "徑向止付螺絲孔", "外徑 De 自動"] {
        click(&mut h, label);
    }
    save(&mut h, "tour_wheel");
    click(&mut h, "蝸桿 (主動)");
    for label in ["左面導角", "右面導角", "心軸孔", "六角形", "節圓直徑 d 自動", "齒長 L 自動"] {
        click(&mut h, label);
    }
    save(&mut h, "tour_worm");
    click(&mut h, "蝸輪 (從動)");
    click(&mut h, "圓柱形");
    save(&mut h, "worm_cylindrical");
}

#[test]
#[ignore]
fn pictures_of_bevel_gears() {
    let mut h = open_kind(AssemblyKind::Bevel);
    click(&mut h, "大齒輪 (從動)");
    save(&mut h, "bevel_gear");
    for label in ["螺旋齒", "徑向止付螺絲孔", "2 孔", "六角形", "背面厚度 T 自動"] {
        click(&mut h, label);
    }
    enter(&mut h, "軸角 Σ", 75.0);
    save(&mut h, "tour_bevel_gear");
    click(&mut h, "小齒輪 (主動)");
    for label in ["左旋", "左軸", "左軸加一段", "右肩部", "貫穿"] {
        click(&mut h, label);
    }
    save(&mut h, "tour_bevel_pinion");
    h.get_by_label("背面厚度 T 自動").focus();
    h.run_steps(5);
    save(&mut h, "bevel_marked");
    enter(&mut h, "齒寬 b", 60.0);
    save(&mut h, "bevel_error");
    enter(&mut h, "齒寬 b", 70.0);
    save(&mut h, "bevel_sketch");
    // other proportions
    for (i, (z1, z2, angle, b)) in [(20, 20, 90.0, 9.0), (15, 90, 90.0, 20.0), (24, 30, 45.0, 14.0), (20, 22, 130.0, 8.0), (60, 80, 90.0, 40.0)].into_iter().enumerate() {
        let mut spec = example(AssemblyKind::Bevel);
        spec.common.face_width = b;
        if let Assembly::Bevel { shaft_angle, pinion, gear, .. } = &mut spec.assembly {
            (*shaft_angle, pinion.teeth, gear.teeth) = (angle, z1, z2);
            pinion.hub_left.diameter = 18.0;
        }
        let mut h = open([1480.0, 1500.0], Some(spec));
        save(&mut h, &format!("bevel_{i}_pinion"));
        click(&mut h, "大齒輪 (從動)");
        save(&mut h, &format!("bevel_{i}_gear"));
    }
}

#[test]
#[ignore]
fn pictures_of_roller_cams() {
    let spec = example(AssemblyKind::RollerCam);
    let mut h = open([1480.0, 1420.0], Some(spec.clone()));
    save(&mut h, "roller_cam_cam");
    click(&mut h, "軸承盤 (從動)");
    save(&mut h, "roller_cam_disc");
    click(&mut h, "滾子");
    save(&mut h, "roller_cam_roller");
    // other proportions
    let mut specs = Vec::new();
    for (count, starts, d, circle, hand) in [(8, 1, 16.0, 80.0, Hand::Left), (60, 2, 10.0, 260.0, Hand::Right), (15, 3, 6.0, 110.0, Hand::Right)] {
        let mut spec = spec.clone();
        spec.common.helix_hand = hand;
        if let Assembly::RollerCam { cam, disc, rollers, .. } = &mut spec.assembly {
            (cam.shaft_left, cam.shaft_right, cam.starts) = (Vec::new(), Vec::new(), starts);
            (rollers.count, rollers.diameter, rollers.width, rollers.circle_diameter) = (count, d, 0.7 * d, circle);
            rollers.enabled = count != 15;
            disc.bolts.diameter = 4.5;
            disc.hub_left = Hub { enabled: true, diameter: 0.4 * circle, length: 10.0 };
            disc.hub_right = Hub { enabled: count == 60, diameter: 50.0, length: 6.0 };
        }
        specs.push(spec);
    }
    for (i, spec) in specs.into_iter().enumerate() {
        let mut h = open([1480.0, 1420.0], Some(spec));
        save(&mut h, &format!("roller_cam_{i}_cam"));
        click(&mut h, "軸承盤 (從動)");
        save(&mut h, &format!("roller_cam_{i}_disc"));
        click(&mut h, "滾子");
        save(&mut h, &format!("roller_cam_{i}_roller"));
    }
}

#[test]
#[ignore]
fn pictures_of_strain_wave_gears() {
    let tabs = ["柔輪", "剛輪", "波產生器 (主動)", "柔性軸承"];
    let example = example(AssemblyKind::StrainWave);
    let mut specs = vec![("cup", example.clone())];
    let mut variant = |name: &'static str, change: &dyn Fn(&mut Common, &mut WaveProfile, &mut Flexspline, &mut WaveGenerator, &mut FlexBearing)| {
        let mut spec = example.clone();
        let Assembly::StrainWave { profile, flexspline, generator, bearing, .. } = &mut spec.assembly else { unreachable!() };
        change(&mut spec.common, profile, flexspline, generator, bearing);
        specs.push((name, spec));
    };
    variant("hat", &|_, p, f, g, _| {
        f.bottom = FlexBottom::Hat;
        p.form = WaveForm::Involute;
        g.shaft_right = vec![ShaftStep { diameter: 12.0, length: 14.0 }, ShaftStep { diameter: 9.0, length: 20.0 }];
    });
    variant("shaft", &|_, _, f, g, b| {
        f.bore = Bore { enabled: true, size: 5.0, depth: 9.0, side: Side::Right, ..Default::default() };
        f.shaft = vec![ShaftStep { diameter: 14.0, length: 6.0 }, ShaftStep { diameter: 10.0, length: 12.0 }];
        g.hub_right = Hub { enabled: true, diameter: 20.0, length: 4.0 };
        b.mode = FlexBearingMode::None;
    });
    variant("tube", &|c, _, f, g, b| {
        (c.module, c.face_width, f.teeth, f.bottom) = (1.5, 12.0, 24, FlexBottom::None);
        (g.hub_left.enabled, g.set_screw.enabled) = (false, false);
        b.mode = FlexBearingMode::Reserve;
    });
    variant("many", &|c, _, f, _, _| (c.module, c.face_width, f.teeth) = (0.25, 10.0, 240));
    save_tabs("wave", &specs, tabs);
}

/// Pictures of every tab of each spec, whose names begin with `set`.
fn save_tabs(set: &str, specs: &[(&str, GearSpec)], tabs: [&str; 4]) {
    std::thread::scope(|s| {
        for (name, spec) in specs {
            s.spawn(move || {
                let mut h = open([1480.0, 1420.0], Some(spec.clone()));
                for (i, tab) in tabs.into_iter().enumerate() {
                    click(&mut h, tab);
                    save(&mut h, &format!("{set}_{name}_{i}"));
                }
            });
        }
    });
}

#[test]
#[ignore]
fn pictures_of_simple_strain_wave_gears() {
    let example = example(AssemblyKind::StrainWaveLite);
    let mut specs = vec![("bar", example.clone())];
    let mut variant = |name: &'static str, change: &dyn Fn(&mut Common, &mut Flexspline, &mut WaveArm, &mut ArmBearings)| {
        let mut spec = example.clone();
        let Assembly::StrainWaveLite { flexspline, arm, bearings, .. } = &mut spec.assembly else { unreachable!() };
        change(&mut spec.common, flexspline, arm, bearings);
        specs.push((name, spec));
    };
    variant("disc", &|_, f, a, b| {
        f.shoulder = Shoulder { enabled: true, diameter: 17.0, length: 12.0, spacer: Spacer { enabled: false, ..Default::default() } };
        (a.shape, a.seat, b.enabled) = (ArmShape::Disc, Seat::Hole, false);
        a.shaft_left = vec![ShaftStep { diameter: 12.0, length: 10.0 }, ShaftStep { diameter: 8.0, length: 16.0 }];
        (a.hub_left.enabled, a.set_screw.enabled) = (false, false);
    });
    variant("thin", &|c, f, a, b| {
        (c.module, c.face_width, f.teeth, f.bottom) = (1.5, 16.0, 80, FlexBottom::Hat);
        (b.inner_diameter, b.outer_diameter, b.width) = (25.0, 42.0, 9.0);
        a.bore = Bore { enabled: true, shape: BoreShape::Hex, size: 8.0, depth: 12.0, side: Side::Left };
        a.hub_right = Hub { enabled: true, diameter: 30.0, length: 6.0 };
        a.spacer.enabled = false;
    });
    variant("small", &|c, f, a, b| {
        (c.module, c.face_width, f.teeth, f.bottom) = (0.5, 6.0, 40, FlexBottom::None);
        (a.hub_left.enabled, a.set_screw.enabled, a.bore.size) = (false, false, 2.0);
        (b.inner_diameter, b.outer_diameter, b.width) = (2.0, 7.5, 2.5);
    });
    save_tabs("lite", &specs, ["柔輪", "剛輪", "轉臂 (主動)", "兩個軸承"]);
}

/// The examples whose pages differ from those of the other types, as shown in the README.
#[test]
#[ignore]
fn pictures_of_examples() {
    std::thread::scope(|s| {
        for k in [AssemblyKind::RollerCam, AssemblyKind::StrainWave, AssemblyKind::StrainWaveLite] {
            s.spawn(move || save(&mut open([1480.0, 920.0], Some(example(k))), &format!("example_{}", k.key())));
        }
        s.spawn(|| {
            // the shoulder for a bearing, seen from the output side
            let mut h = open([1480.0, 920.0], Some(example(AssemblyKind::StrainWave)));
            click(&mut h, "另一側");
            enter_all(&mut h, &[("肩部直徑 D2", 25.0)]);
            save(&mut h, "example_shoulder");
        });
    });
}

/// The whole legend of every part.
#[test]
#[ignore]
fn pictures_of_legends() {
    for k in AssemblyKind::ALL {
        let mut spec = example(k);
        if WITH_TOOTH_TYPES.contains(&k) {
            spec.common.helix_angle = 15.0;
        }
        let mut h = open([1480.0, 1500.0], Some(spec));
        let tabs = ["小齒輪", "大齒輪 (從動)", "內齒輪", "太陽輪", "行星輪", "齒條", "蝸桿 (主動)", "蝸輪 (從動)", "小齒輪 (主動)"];
        for (i, tab) in tabs.into_iter().enumerate() {
            let is_button = |n: egui_kittest::Node| n.accesskit_node().role() != egui::accesskit::Role::Label;
            if h.query_all_by_label(tab).any(is_button) {
                click(&mut h, tab);
                save(&mut h, &format!("legend_{}_{i}", k.key()));
            }
        }
    }
}

#[test]
#[ignore]
fn pictures_of_large_models() {
    let mut h = open([1480.0, 920.0], None);
    enter(&mut h, "模數 m", 0.5);
    enter(&mut h, "齒數 z", 99_999_999.0);
    save(&mut h, "too_large");
    enter(&mut h, "模數 m", 2.0);
    enter(&mut h, "齒數 z", 12000.0);
    save(&mut h, "large");
    click(&mut h, "產生模型");
    save(&mut h, "large_built");
    let mut h = open_kind(AssemblyKind::Planetary);
    enter(&mut h, "太陽輪齒數 z1", 30_000.0);
    enter(&mut h, "行星輪齒數 z2", 9_000.0);
    save(&mut h, "large_planetary");
    let mut h = open_kind(AssemblyKind::RackPinion);
    click(&mut h, "齒條");
    enter(&mut h, "依齒數", 50_000.0);
    enter(&mut h, "厚度 b", 0.5);
    save(&mut h, "large_rack");
}

// ---------------------------------------------------------------------------

#[test]
fn type_cards_switch_the_assembly() {
    let mut h = open([1480.0, 920.0], None);
    assert_eq!(h.state().spec().assembly.kind(), AssemblyKind::Single);
    for k in AssemblyKind::ALL.into_iter().rev() {
        click(&mut h, k.label_zh());
        let mut expected = example(k).assembly;
        if let Some(sizing) = expected.sizing_mut() {
            *sizing = Sizing::default();
        }
        assert_eq!(h.state().spec().assembly, expected);
    }
}

#[test]
fn tooth_type_buttons_set_helical_and_herringbone() {
    for k in WITH_TOOTH_TYPES {
        let mut h = open([1480.0, 920.0], Some(example(k)));
        assert_eq!((common(&h).helix_angle, common(&h).herringbone), (0.0, false));
        click(&mut h, "斜齒輪");
        assert_eq!((common(&h).helix_angle, common(&h).herringbone), (15.0, false));
        click(&mut h, "左旋");
        assert_eq!(common(&h).helix_hand, Hand::Left);
        click(&mut h, "人字齒輪");
        assert_eq!((common(&h).helix_angle, common(&h).herringbone), (30.0, true));
        click(&mut h, "正齒輪");
        assert_eq!((common(&h).helix_angle, common(&h).herringbone), (0.0, false));
    }
}

#[test]
fn both_sizing_modes_keep_their_own_numbers() {
    let mut h = open([1480.0, 920.0], Some(example(AssemblyKind::Pair)));
    enter(&mut h, "小齒輪齒數 z1", 20.0);
    enter(&mut h, "大齒輪齒數 z2", 40.0);
    h.get_by_label_contains("中心距 60.0000 mm · 減速比 2.0000");

    click(&mut h, "中心距模式");
    enter(&mut h, "中心距 a", 50.0);
    enter(&mut h, "減速比 i", 2.5);
    assert_eq!((sizing(&h).center_distance, sizing(&h).ratio), (50.0, 2.5));
    h.get_by_label_contains("小齒輪 14 齒 · 大齒輪 35 齒");
    assert_eq!(entered(&h), [(20, 0.0), (40, 0.0)]);

    click(&mut h, "齒數模式");
    h.get_by_label_contains("中心距 60.0000 mm");
    click(&mut h, "中心距模式");
    h.get_by_label_contains("小齒輪 14 齒 · 大齒輪 35 齒");

    // the result can be taken over for further changes
    click(&mut h, "帶入齒數模式");
    assert_eq!(sizing(&h).mode, SizingMode::Teeth);
    let [(z1, x1), (z2, x2)] = entered(&h)[..] else { panic!("two gears expected") };
    assert!((z1, z2) == (14, 35) && x1 > 0.3 && x2 > 0.1, "{z1} {x1} {z2} {x2}");
    h.get_by_label_contains("中心距 50.0000 mm · 減速比 2.5000");
}

#[test]
fn center_distance_mode_works_for_every_set() {
    for (k, z1, z2, a) in [
        (AssemblyKind::Pair, "小齒輪齒數 z1", "大齒輪齒數 z2", 55.5),
        (AssemblyKind::Internal, "小齒輪齒數 z1", "內齒輪齒數 z2", 16.0),
        (AssemblyKind::Planetary, "太陽輪齒數 z1", "行星輪齒數 z2", 55.5),
    ] {
        let mut spec = example(k);
        // a file may leave the numbers of the other mode out
        *spec.assembly.sizing_mut().unwrap() = Sizing::default();
        let mut h = open([1480.0, 920.0], Some(spec));
        click(&mut h, "中心距模式");
        assert!(sizing(&h).center_distance > 20.0 && sizing(&h).ratio >= 2.0, "{:?}", sizing(&h));
        click(&mut h, "自訂齒數");
        enter(&mut h, z1, 24.0);
        enter(&mut h, z2, if k == AssemblyKind::Internal { 40.0 } else { 30.0 });
        enter(&mut h, "中心距 a", a);
        assert_eq!(h.state().error(), None);
        assert_eq!(sizing(&h).center_distance, a);
        // far away from these teeth: the message tells what is possible
        enter(&mut h, "中心距 a", 3.0 * a);
        assert!(h.state().error().unwrap().contains("可用的中心距是"));
        h.get_by_label("— (自動)");
        click(&mut h, "依減速比自動");
    }
}

#[test]
fn center_distance_mode_starts_from_the_present_gears() {
    let mut h = open([1480.0, 920.0], None);
    click(&mut h, AssemblyKind::Internal.label_zh());
    click(&mut h, "人字齒輪");
    click(&mut h, "中心距模式");
    assert_eq!((sizing(&h).center_distance, sizing(&h).ratio), (27.712812921, 2.5));
    h.get_by_label_contains("小齒輪 16 齒 · 內齒輪 40 齒\n→ 減速比 2.5000 · 轉位 x1 = 0.000，x2 = 0.000");
    // from now on the mode has its own numbers
    click(&mut h, "齒數模式");
    enter(&mut h, "內齒輪齒數 z2", 44.0);
    click(&mut h, "中心距模式");
    assert_eq!((sizing(&h).center_distance, sizing(&h).ratio), (27.712812921, 2.5));
}

#[test]
fn a_gear_can_get_its_own_thickness() {
    let mut h = open([1480.0, 920.0], Some(example(AssemblyKind::Pair)));
    let widths = |h: &Harness<'static, App>| match &h.state().spec().assembly {
        Assembly::Pair { pinion, gear, .. } => (pinion.face_width, gear.face_width),
        _ => unreachable!(),
    };
    click(&mut h, "同共用");
    enter(&mut h, "厚度 b", 14.5);
    assert_eq!((widths(&h), common(&h).face_width), ((14.5, 0.0), 10.0));
    click(&mut h, "大齒輪 (從動)");
    click(&mut h, "同共用");
    assert_eq!(widths(&h), (14.5, 10.0));
    click(&mut h, "同共用");
    assert_eq!(widths(&h), (14.5, 0.0));
}

#[test]
fn a_loaded_helix_angle_is_kept() {
    let mut spec = example(AssemblyKind::Pair);
    spec.common.helix_angle = 22.5;
    let mut h = open([1480.0, 920.0], Some(spec));
    click(&mut h, "人字齒輪");
    assert_eq!((common(&h).helix_angle, common(&h).herringbone), (22.5, true));
}

#[test]
fn shaft_options_can_be_switched() {
    let mut h = open([1480.0, 920.0], None);
    for (label, shape) in [("六角形", BoreShape::Hex), ("方形", BoreShape::Square), ("圓形", BoreShape::Round)] {
        click(&mut h, label);
        assert_eq!(gear(&h).bore.shape, shape);
    }
    click(&mut h, "右肩部");
    assert!(gear(&h).hub_right.enabled);
    click(&mut h, "兩側");
    assert_eq!(gear(&h).set_screw.side, HubSide::Both);
    // removing the left hub moves the screw to the one that is left
    click(&mut h, "左肩部");
    assert_eq!(gear(&h).set_screw.side, HubSide::Right);
    click(&mut h, "徑向止付螺絲孔");
    assert!(!gear(&h).set_screw.enabled);
}

#[test]
fn external_gears_can_get_spokes() {
    let mut h = open([1480.0, 920.0], None);
    assert!(h.query_by_label("輪輻數量 Na").is_none());
    enter(&mut h, "齒數 z", 48.0);
    click(&mut h, "輪輻");
    assert_eq!(gear(&h).spokes, Spokes { enabled: true, ..Default::default() });
    enter(&mut h, "輪輻數量 Na", 6.0);
    for (label, value) in [("輪轂直徑 Dn", 30.0), ("輪緣厚度 E", 5.0), ("輪輻寬度 Wa", 8.0), ("輪輻厚度 Ta", 4.0), ("輪輻圓角 R", 2.0)] {
        // the field begins with the dimension that was chosen automatically
        click(&mut h, &format!("{label} 自動"));
        enter(&mut h, label, value);
        assert_eq!(h.state().error(), None, "{label}");
    }
    let own = Spokes { enabled: true, count: 6, width: 8.0, thickness: 4.0, hub_diameter: 30.0, rim_thickness: 5.0, fillet: 2.0, ..Default::default() };
    assert_eq!(gear(&h).spokes, own);
    // thinner ones can be flush with a face or lie at a distance from the middle
    for (label, position) in [("貼上面", SpokePosition::Right), ("貼下面", SpokePosition::Left), ("置中", SpokePosition::Center)] {
        click(&mut h, label);
        assert_eq!(gear(&h).spokes, Spokes { position, ..own.clone() });
        assert!(h.query_by_label("偏移距離 Oa").is_none());
    }
    click(&mut h, "偏移");
    enter(&mut h, "偏移距離 Oa", -1.5);
    assert_eq!((h.state().error(), gear(&h).spokes), (None, Spokes { position: SpokePosition::Offset, offset: -1.5, ..own.clone() }));
    enter(&mut h, "偏移距離 Oa", 0.0);
    click(&mut h, "置中");
    // but not those that are as thick as the gear
    click(&mut h, "輪輻厚度 Ta 自動");
    assert!(h.query_by_label("置中").is_none());
    click(&mut h, "輪輻厚度 Ta 自動");
    enter(&mut h, "輪輻厚度 Ta", 4.0);
    // they are also in the legend
    for text in ["輪輻寬度", "輪輻厚度", "輪轂直徑", "輪緣厚度 (齒根到輪輻)", "輪輻圓角"] {
        h.get_by_label(text);
    }
    click(&mut h, "輪輻寬度 Wa 自動");
    assert_eq!(gear(&h).spokes, Spokes { width: 0.0, ..own.clone() });
    // what is impossible is explained
    enter(&mut h, "輪轂直徑 Dn", 10.0);
    assert!(h.state().error().unwrap().contains("spokes.hub_diameter"));
    enter(&mut h, "輪轂直徑 Dn", 30.0);
    click(&mut h, "輪輻");
    assert!(!gear(&h).spokes.enabled && h.query_by_label("輪輻數量 Na").is_none());

    // both gears of a set, but no worm wheels
    let mut h = open_kind(AssemblyKind::Pair);
    click(&mut h, "大齒輪 (從動)");
    click(&mut h, "輪輻");
    let Assembly::Pair { pinion, gear, .. } = &h.state().spec().assembly else { panic!() };
    assert_eq!([pinion.spokes.enabled, gear.spokes.enabled], [false, true]);
    assert!(open_kind(AssemblyKind::Worm).query_by_label("輪輻").is_none());
}

#[test]
fn each_end_face_can_get_a_chamfer() {
    let chamfer = |left, right, size, edges| Chamfer { left, right, size, edges };
    let mut h = open([1480.0, 920.0], None);
    assert!(h.query_by_label("大小 C").is_none());
    click(&mut h, "左面導角");
    assert_eq!(gear(&h).chamfer, chamfer(true, false, 0.5, ChamferEdges::Tip));
    h.get_by_label("齒頂導角 (左面)");
    click(&mut h, "整圈齒形");
    click(&mut h, "右面導角");
    enter(&mut h, "大小 C", 0.7);
    assert_eq!(gear(&h).chamfer, chamfer(true, true, 0.7, ChamferEdges::Profile));
    h.get_by_label("整圈齒形導角 (左右兩面)");
    click(&mut h, "左面導角");
    assert_eq!(gear(&h).chamfer, chamfer(false, true, 0.7, ChamferEdges::Profile));
    click(&mut h, "右面導角");
    assert!(h.query_by_label("大小 C").is_none());

    // the size is a choice of the user, but it adapts to what is possible
    enter(&mut h, "模數 m", 1.0);
    enter(&mut h, "直徑 D1", 14.0);
    click(&mut h, "左面導角");
    assert_eq!(gear(&h).chamfer.size, 0.43);
    click(&mut h, "齒頂");
    enter(&mut h, "大小 C", 1.5);
    click(&mut h, "整圈齒形");
    assert_eq!(gear(&h).chamfer.size, 0.43);
    enter(&mut h, "大小 C", 3.0);
    assert!(h.state().error().unwrap().contains("導角大小 3.0 超出範圍"));

    // the ring of a set has its own chamfers
    let mut spec = example(AssemblyKind::Planetary);
    spec.common.module = 0.8;
    if let Assembly::Planetary { sun, planet, .. } = &mut spec.assembly {
        (sun.bore.enabled, planet.bore.enabled) = (false, false);
    }
    let mut h = open([1480.0, 920.0], Some(spec));
    click(&mut h, "內齒輪");
    click(&mut h, "右面導角");
    match &h.state().spec().assembly {
        Assembly::Planetary { sun, planet, ring, .. } => {
            assert_eq!(ring.chamfer, chamfer(false, true, 0.2, ChamferEdges::Tip));
            assert_eq!((&sun.chamfer, &planet.chamfer), (&Chamfer::default(), &Chamfer::default()));
        }
        _ => unreachable!(),
    }
}

fn step(diameter: f64, length: f64) -> ShaftStep {
    ShaftStep { diameter, length }
}

#[test]
fn gears_get_stepped_shafts_and_blind_bores() {
    let mut h = open([1480.0, 920.0], None);
    // between the bore and the left hub, and between the bore and the tooth roots
    click(&mut h, "左軸");
    click(&mut h, "右軸");
    assert_eq!((gear(&h).shaft_left, gear(&h).shaft_right), (vec![step(15.0, 10.0)], vec![step(25.5, 10.0)]));
    click(&mut h, "右軸加一段");
    click(&mut h, "右軸加一段");
    enter(&mut h, "右軸第 2 段直徑", 12.0);
    enter(&mut h, "右軸第 2 段長度", 22.5);
    assert_eq!(gear(&h).shaft_right, [step(25.5, 10.0), step(12.0, 22.5), step(14.5, 10.0)]);
    h.get_by_label("右軸第 2 段");
    h.get_by_label("Ø12 × 22.5 mm");
    click(&mut h, "移除右軸第 1 段");
    assert_eq!(gear(&h).shaft_right, [step(12.0, 22.5), step(14.5, 10.0)]);

    // a shaft that is too thin for the bore, unless the bore ends before it
    enter(&mut h, "右軸第 2 段直徑", 8.0);
    assert!(h.state().error().unwrap().contains("右軸第 2 段處最多 7.6 mm"));
    let bore = |h: &Harness<'static, App>| (gear(h).bore.depth, gear(h).bore.side);
    h.get_by_label("貫穿").click();
    settle(&mut h);
    // half of 8 + 10 + 10 + 22.5 + 10 mm, on the side of the set screw
    assert_eq!((bore(&h), h.state().error()), ((30.3, Side::Left), None));
    enter(&mut h, "深度 Bh", 24.0);
    h.get_by_label("盲孔深度 (由左端)");
    enter(&mut h, "右軸第 2 段直徑", 9.0);
    click(&mut h, "貫穿");
    assert_eq!(bore(&h).0, 0.0);
}

#[test]
fn removing_the_last_section_removes_the_shaft() {
    let mut h = open([1480.0, 920.0], None);
    click(&mut h, "左軸");
    click(&mut h, "移除左軸第 1 段");
    assert_eq!(gear(&h), match example(AssemblyKind::Single).assembly {
        Assembly::Single { gear } => gear,
        _ => unreachable!(),
    });
    assert!(h.query_by_label("左軸加一段").is_none());
    click(&mut h, "左軸");
    click(&mut h, "左軸");
    assert_eq!(gear(&h).shaft_left, []);
}

fn carrier(h: &Harness<'static, App>) -> Carrier {
    match &h.state().spec().assembly {
        Assembly::Planetary { carrier, .. } => carrier.clone(),
        a => panic!("no carrier: {a:?}"),
    }
}

#[test]
fn a_carrier_can_be_made_and_every_dimension_set() {
    let mut h = open([1480.0, 920.0], None);
    click(&mut h, "行星齒輪組件");
    click(&mut h, "行星架");
    assert!(!carrier(&h).enabled);
    h.get_by_label_contains("模型就緒：5 個零件");
    click(&mut h, "產生行星架");
    h.get_by_label_contains("模型就緒：6 個零件");
    h.get_by_label_contains("行星架：盤 Ø70.8 × 5 · 軸銷 3 × Ø4.8，長 10.5 · 位置圓 Ø60 · 軸長 20 · 全長 35.5");
    // automatic dimensions start from what they are when the user takes over
    click(&mut h, "盤徑 Dc 自動");
    click(&mut h, "軸銷直徑 dp 自動");
    click(&mut h, "軸銷長度 Lp 自動");
    assert_eq!((carrier(&h).diameter, carrier(&h).seat_diameter, carrier(&h).pin_length), (70.8, 4.8, 10.5));
    enter(&mut h, "盤徑 Dc", 80.0);
    enter(&mut h, "軸銷長度 Lp", 12.0);
    enter(&mut h, "盤厚 t", 6.5);
    enter(&mut h, "間隙 g", 1.0);
    click(&mut h, "輸出軸加一段");
    enter(&mut h, "輸出軸第 3 段直徑", 14.0);
    enter(&mut h, "輸出軸第 3 段長度", 3.0);
    click(&mut h, "中心孔");
    click(&mut h, "方形");
    click(&mut h, "貫穿");
    click(&mut h, "行星輪左側");
    let expected = Carrier {
        enabled: true,
        side: Side::Left,
        diameter: 80.0,
        thickness: 6.5,
        gap: 1.0,
        seat: Seat::Pin,
        seat_diameter: 4.8,
        pin_length: 12.0,
        bore: Bore { enabled: true, shape: BoreShape::Square, size: 5.0, depth: 14.8, side: Side::Right },
        shaft: vec![step(16.0, 6.0), step(10.0, 14.0), step(14.0, 3.0)],
    };
    assert_eq!(carrier(&h), expected);
    h.get_by_label("盲孔深度 (由右端)");
    click(&mut h, "孔");
    h.get_by_label("行星輪軸孔直徑");
    assert!(h.query_by_label("軸銷長度 Lp 自動").is_none());
    // the plate must hold the planets
    enter(&mut h, "盤徑 Dc", 60.0);
    assert!(h.state().error().unwrap().contains("carrier.diameter must be at least 65.2"));
    h.get_by_label_contains("盤徑 60 太小");
    click(&mut h, "盤徑 Dc 自動");

    // the same shapes for a set of another size
    let mut spec = example(AssemblyKind::Planetary);
    spec.common.module = 0.5;
    if let Assembly::Planetary { sun, planet, .. } = &mut spec.assembly {
        (sun.bore.size, planet.bore.size) = (2.0, 2.0);
    }
    let mut h = open([1480.0, 920.0], Some(spec));
    click(&mut h, "行星架");
    click(&mut h, "產生行星架");
    assert_eq!((carrier(&h).thickness, carrier(&h).shaft), (1.3, vec![step(4.0, 1.5), step(2.5, 3.5)]));
}

#[test]
fn large_models_are_built_when_the_user_asks() {
    let mut spec = example(AssemblyKind::Single);
    if let Assembly::Single { gear } = &mut spec.assembly {
        gear.teeth = 9000;
    }
    let mut h = open([1480.0, 920.0], Some(spec));
    // the dimensions are there, the solid is not
    h.get_by_label("18004.000");
    h.get_by_label_contains("模型很大");
    assert!(h.query_by_label_contains("模型就緒").is_none());
    click(&mut h, "產生模型");
    h.get_by_label_contains("模型就緒：1 個零件");
    assert!(h.query_by_label("產生模型").is_none());

    // changes need a new decision; exporting is one
    enter(&mut h, "齒數 z", 8500.0);
    assert!(h.query_by_label_contains("模型就緒").is_none());
    let out = std::env::temp_dir().join(format!("gear-gen-gui-large-{}.stl", std::process::id()));
    click(&mut h, "STL (.stl)");
    h.state_mut().export_to(&out);
    settle(&mut h);
    h.get_by_label_contains("已匯出 1 個檔案");
    assert!(std::fs::metadata(&out).unwrap().len() > 50_000_000);
    std::fs::remove_file(&out).unwrap();

    // a number of teeth for which no computer has enough memory
    enter(&mut h, "模數 m", 0.5);
    enter(&mut h, "齒數 z", 99_999_999.0);
    assert_eq!(h.state().error(), None);
    h.get_by_label("50000000.500");
    h.get_by_label_contains("這台電腦無法產生實體：約 600,000,000 個面");
    h.get_by_label_contains("STL 格式的座標只有單精度");
    assert!(h.query_by_label("產生模型").is_none());
    h.state_mut().export_to(&out);
    settle(&mut h);
    h.get_by_label_contains("無法匯出：尺寸已算好");
    assert!(!out.exists());
    // back to a usual one
    enter(&mut h, "齒數 z", 60.0);
    h.get_by_label_contains("模型就緒：1 個零件");
}

#[test]
fn absurd_sizes_do_not_block_the_window() {
    let mut cases = Vec::new();
    let changes: [fn(&mut WormPart); 3] = [|w| w.pitch_diameter = 1e12, |w| w.starts = 1_000_000_000, |w| w.length = 1e12];
    for change in changes {
        let mut spec = example(AssemblyKind::Worm);
        if let Assembly::Worm { worm, .. } = &mut spec.assembly {
            change(worm);
        }
        cases.push(spec);
    }
    for kind in AssemblyKind::ALL {
        let mut spec = example(kind);
        spec.common.face_width = 1e6;
        cases.push(spec);
    }
    for spec in cases {
        let start = Instant::now();
        open([1280.0, 860.0], Some(spec.clone()));
        assert!(start.elapsed() < Duration::from_secs(30), "{spec:?} took {:?}", start.elapsed());
    }
}

fn rack(h: &Harness<'static, App>) -> RackPart {
    match &h.state().spec().assembly {
        Assembly::RackPinion { rack, .. } => rack.clone(),
        a => panic!("not a rack: {a:?}"),
    }
}

#[test]
fn a_rack_gets_its_length_and_height() {
    let mut h = open([1480.0, 920.0], None);
    click(&mut h, "齒輪齒條組件");
    h.get_by_label_contains("中心距 20.0000 mm\n→ 小齒輪每轉一圈，齒條移動 125.6637 mm");
    click(&mut h, "齒條");
    enter(&mut h, "依齒數", 21.0);
    assert_eq!((rack(&h).teeth, rack(&h).length), (21, 0.0));
    // own length, which starts from the present one; the complete teeth are counted
    click(&mut h, "自訂長度");
    assert_eq!(rack(&h).length, 131.9);
    enter(&mut h, "自訂長度", 150.0);
    h.get_by_label("23 個完整齒");
    click(&mut h, "依齒數");
    assert_eq!((rack(&h).teeth, rack(&h).length), (23, 0.0));

    h.get_by_label("總高 (底面到齒頂)");
    click(&mut h, "總高 H 自動");
    assert_eq!(rack(&h).height, 10.5);
    enter(&mut h, "總高 H", 16.0);
    h.get_by_label_contains("總高 H = 16 · 齒高 4.5 · 節線高 H0 = 14 · 小齒輪軸心到底面 34");
    enter(&mut h, "總高 H", 4.0);
    assert!(h.state().error().unwrap().contains("齒條總高 4.0 太小，至少需 5.5"));
    click(&mut h, "總高 H 自動");
    assert_eq!(rack(&h).height, 0.0);
    // the pinion has its own settings
    click(&mut h, "小齒輪");
    click(&mut h, "六角形");
    assert_eq!(h.state().error(), None);
}

#[test]
fn both_sides_of_a_rack_can_get_a_shoulder_or_a_recess() {
    let side = |shape, height, depth| RackSide { shape, height, depth };
    let mut h = open([1480.0, 920.0], Some(example(AssemblyKind::RackPinion)));
    click(&mut h, "齒條");
    assert!(h.query_by_label("高度 H1").is_none() && h.query_by_label("高度 H2").is_none());
    click(&mut h, "左側肩部");
    enter(&mut h, "高度 H1", 2.5);
    enter(&mut h, "凸出 W1", 6.0);
    assert_eq!((rack(&h).left, rack(&h).right), (side(SideShape::Shoulder, 2.5, 6.0), RackSide::default()));
    h.get_by_label("左側肩部凸出");
    click(&mut h, "右側凹入");
    enter(&mut h, "高度 H2", 4.0);
    enter(&mut h, "深度 W2", 1.5);
    assert_eq!((rack(&h).left, rack(&h).right), (side(SideShape::Shoulder, 2.5, 6.0), side(SideShape::Recess, 4.0, 1.5)));
    h.get_by_label("右側凹入深度");
    click(&mut h, "左側無");
    assert_eq!(rack(&h).left.shape, SideShape::None);
    assert!(h.query_by_label("高度 H1").is_none());

    // sizes that would not fit a small rack become smaller when they are switched on
    let mut spec = example(AssemblyKind::RackPinion);
    (spec.common.module, spec.common.face_width) = (0.8, 3.0);
    if let Assembly::RackPinion { pinion, .. } = &mut spec.assembly {
        (pinion.bore.enabled, pinion.hub_left.enabled) = (false, false);
    }
    let mut h = open([1480.0, 920.0], Some(spec));
    click(&mut h, "齒條");
    click(&mut h, "左側凹入");
    assert_eq!(rack(&h).left, side(SideShape::Recess, 1.1, 1.1));
    click(&mut h, "右側凹入");
    assert_eq!(rack(&h).right, side(SideShape::Recess, 1.1, 0.7));
    enter(&mut h, "深度 W2", 2.0);
    assert!(h.state().error().unwrap().contains("左右合計 3.1 mm，最多 2.8 mm"));
}

#[test]
fn a_rack_works_in_center_distance_mode() {
    let mut h = open([1480.0, 920.0], None);
    click(&mut h, "齒輪齒條組件");
    click(&mut h, "中心距模式");
    assert_eq!((sizing(&h).center_distance, sizing(&h).ratio), (20.0, 0.0));
    enter(&mut h, "中心距 a", 23.3);
    h.get_by_label_contains("小齒輪 23 齒 · 轉位 x1 = 0.150");
    enter(&mut h, "中心距 a", 21.5);
    click(&mut h, "自訂齒數");
    h.get_by_label_contains("小齒輪 20 齒 · 轉位 x1 = 0.750");
    enter(&mut h, "小齒輪齒數 z1", 22.0);
    h.get_by_label_contains("小齒輪 22 齒 · 轉位 x1 = -0.250");
    enter(&mut h, "中心距 a", 30.0);
    assert!(h.state().error().unwrap().contains("可用的中心距是"));
    enter(&mut h, "中心距 a", 23.3);
    h.get_by_label_contains("小齒輪 22 齒 · 轉位 x1 = 0.650");
    click(&mut h, "帶入齒數模式");
    assert_eq!(sizing(&h).mode, SizingMode::Teeth);
    assert!(matches!(entered(&h)[..], [(22, x)] if (x - 0.65).abs() < 1e-9));
    h.get_by_label_contains("中心距 23.3000 mm");
}

fn worm_set(h: &Harness<'static, App>) -> (WormPart, WheelPart) {
    match &h.state().spec().assembly {
        Assembly::Worm { worm, wheel, .. } => (worm.clone(), wheel.clone()),
        a => panic!("not a worm set: {a:?}"),
    }
}

#[test]
fn a_worm_set_has_its_own_page() {
    let mut h = open([1480.0, 920.0], None);
    click(&mut h, "蝸桿蝸輪組件");
    // the lead angle follows from the worm, only its hand is a choice
    assert!(h.query_by_label("人字齒輪").is_none() && h.query_by_label("螺旋角 β").is_none());
    click(&mut h, "左旋");
    assert_eq!(common(&h).helix_hand, Hand::Left);
    enter(&mut h, "蝸桿頭數 z1", 2.0);
    enter(&mut h, "蝸輪齒數 z2", 36.0);
    h.get_by_label_contains("中心距 46.0000 mm · 減速比 18.0000 · 導程角 11.310°");
    h.get_by_label("頭數");
    h.get_by_label("11.31°");
    enter(&mut h, "蝸輪厚度 b", 12.0);
    assert_eq!(common(&h).face_width, 12.0);

    // automatic dimensions start from what they are when the user takes over
    click(&mut h, "節圓直徑 d 自動");
    click(&mut h, "齒長 L 自動");
    assert_eq!((worm_set(&h).0.pitch_diameter, worm_set(&h).0.length), (20.0, 34.0));
    enter(&mut h, "節圓直徑 d", 24.0);
    enter(&mut h, "齒長 L", 50.0);
    h.get_by_label_contains("中心距 48.0000 mm");
    h.get_by_label_contains("導程 12.5664 · 齒長 L = 50");
    enter(&mut h, "節圓直徑 d", 5.0);
    assert!(h.state().error().unwrap().contains("蝸桿節圓直徑 5.0 太小"));
    enter(&mut h, "節圓直徑 d", 24.0);
    // the threads have chamfers only at their tips
    click(&mut h, "右面導角");
    enter(&mut h, "大小 C", 0.8);
    assert!(h.query_by_label("整圈齒形").is_none());
    assert_eq!(worm_set(&h).0.chamfer, Chamfer { right: true, size: 0.8, ..Default::default() });
    click(&mut h, "心軸孔");
    click(&mut h, "右軸加一段");
    assert_eq!(worm_set(&h).0.shaft_right.len(), 3);
    assert!(worm_set(&h).0.bore.enabled && worm_set(&h).1.chamfer == Chamfer::default());

    click(&mut h, "蝸輪 (從動)");
    h.get_by_label("喉圓直徑 (中央的齒頂)");
    click(&mut h, "外徑 De 自動");
    assert_eq!(worm_set(&h).1.outer_diameter, 78.0);
    enter(&mut h, "外徑 De", 79.0);
    h.get_by_label_contains("喉圓 Ø76 · 外徑 Ø79");
    click(&mut h, "左面導角");
    assert!(h.query_by_label("整圈齒形").is_none());
    click(&mut h, "圓柱形");
    assert_eq!(worm_set(&h).1.form, WheelForm::Cylindrical);
    assert!(h.query_by_label("外徑 De").is_none());
    h.get_by_label("齒頂圓直徑 (外徑)");
    click(&mut h, "整圈齒形");
    // not possible for the other form
    click(&mut h, "喉形");
    assert_eq!((worm_set(&h).1.form, worm_set(&h).1.chamfer.edges), (WheelForm::Throated, ChamferEdges::Tip));
    enter(&mut h, "轉位 x", 0.5);
    h.get_by_label_contains("中心距 49.0000 mm");
}

#[test]
fn a_worm_set_works_in_center_distance_mode() {
    let mut h = open([1480.0, 920.0], None);
    click(&mut h, "蝸桿蝸輪組件");
    click(&mut h, "中心距模式");
    assert_eq!((sizing(&h).center_distance, sizing(&h).ratio), (40.0, 30.0));
    enter(&mut h, "中心距 a", 50.0);
    enter(&mut h, "減速比 i", 20.0);
    enter(&mut h, "蝸桿頭數 z1", 2.0);
    h.get_by_label_contains("蝸輪 40 齒 · 轉位 x2 = 0.000 · 蝸桿節圓直徑 20 mm\n→ 減速比 20.0000 · 導程角 11.310°");
    // with own teeth the worm fills what they leave
    click(&mut h, "自訂齒數");
    enter(&mut h, "蝸輪齒數 z2", 38.0);
    h.get_by_label_contains("蝸輪 38 齒 · 轉位 x2 = 0.000 · 蝸桿節圓直徑 24 mm");
    enter(&mut h, "中心距 a", 200.0);
    assert!(h.state().error().unwrap().contains("可用的中心距是"));
    enter(&mut h, "中心距 a", 50.0);
    click(&mut h, "帶入齒數模式");
    assert_eq!((sizing(&h).mode, worm_set(&h).0.pitch_diameter), (SizingMode::Teeth, 24.0));
    assert_eq!((worm_set(&h).0.starts, entered(&h)), (2, vec![(38, 0.0)]));
    h.get_by_label_contains("中心距 50.0000 mm · 減速比 19.0000");
}

fn bevel_set(h: &Harness<'static, App>) -> (f64, f64, BevelPart, BevelPart) {
    match &h.state().spec().assembly {
        Assembly::Bevel { shaft_angle, profile_shift, pinion, gear } => (*shaft_angle, *profile_shift, pinion.clone(), gear.clone()),
        a => panic!("not a bevel gear set: {a:?}"),
    }
}

#[test]
fn bevel_gears_have_their_own_page() {
    let mut h = open([1480.0, 920.0], None);
    click(&mut h, "傘齒輪組件");
    // their axes have no distance, and other options are impossible
    for label in ["中心距模式", "人字齒輪", "斜齒輪", "左面導角", "厚度 b"] {
        assert!(h.query_by_label(label).is_none(), "{label}");
    }
    h.get_by_label_contains("減速比 2.0000 · 外錐距 Re = 44.721 mm (齒寬建議最多 14.9)\n→ 節錐角 δ1 = 26.565°，δ2 = 63.435°");
    enter(&mut h, "小齒輪齒數 z1", 18.0);
    enter(&mut h, "大齒輪齒數 z2", 27.0);
    enter(&mut h, "軸角 Σ", 75.0);
    enter(&mut h, "轉位 x1", 0.25);
    enter(&mut h, "齒寬 b", 11.5);
    let (angle, shift, pinion, gear) = bevel_set(&h);
    assert_eq!((angle, shift, pinion.teeth, gear.teeth, common(&h).face_width), (75.0, 0.25, 18, 27, 11.5));
    h.get_by_label_contains("軸角 Σ = 75°");
    for label in ["-0.25", "節圓錐角 (與軸的夾角)", "安裝距離 (錐頂到背面)"] {
        h.get_by_label(label);
    }

    click(&mut h, "螺旋齒");
    click(&mut h, "左旋");
    assert_eq!((common(&h).helix_angle, common(&h).herringbone, common(&h).helix_hand), (35.0, false, Hand::Left));
    h.get_by_label_contains("縱向重疊比 εβ = ");
    enter(&mut h, "螺旋角 β", 30.0);
    click(&mut h, "直齒");
    assert_eq!(common(&h).helix_angle, 0.0);

    // automatic dimensions start from what they are when the user takes over
    let back = |h: &Harness<'static, App>| (bevel_set(h).2.back_thickness, bevel_set(h).3.back_thickness);
    click(&mut h, "背面厚度 T 自動");
    // 0.15 rf tan δ of the pinion
    assert_eq!(back(&h), (1.3, 0.0));
    enter(&mut h, "背面厚度 T", 3.0);
    assert_eq!(back(&h), (3.0, 0.0));
    enter(&mut h, "背面厚度 T", 40.0);
    assert!(h.state().error().unwrap().contains("小齒輪: 背面厚度 40.0 超出範圍"));
    h.get_by_label("修正參數後，這裡會列出各尺寸。");
    enter(&mut h, "背面厚度 T", 3.0);
    h.get_by_label("背面厚度 (齒根到背面)");
}

#[test]
fn bodies_of_bevel_gears_fit_their_flat_faces() {
    let mut spec = example(AssemblyKind::Bevel);
    (spec.common.module, spec.common.face_width) = (1.0, 6.0);
    if let Assembly::Bevel { pinion, gear, .. } = &mut spec.assembly {
        *pinion = BevelPart { teeth: 16, ..Default::default() };
        *gear = BevelPart { teeth: 24, ..Default::default() };
        // as they are in a new file, but switched off
        for part in [pinion, gear] {
            (part.bore.enabled, part.hub_left.enabled, part.hub_right.enabled) = (false, false, false);
        }
    }
    let mut h = open([1480.0, 920.0], Some(spec));
    for tab in ["小齒輪 (主動)", "大齒輪 (從動)"] {
        click(&mut h, tab);
        // `click` also checks that there is no error
        for label in ["心軸孔", "六角形", "左肩部", "右肩部", "徑向止付螺絲孔", "左軸", "右軸", "右軸加一段", "貫穿"] {
            click(&mut h, label);
        }
    }
    let (.., pinion, gear) = bevel_set(&h);
    for part in [pinion, gear] {
        assert!(part.set_screw.enabled && part.shaft_right.len() == 2 && part.bore.depth > 0.0, "{part:?}");
    }
}

fn roller_cam(h: &Harness<'static, App>) -> (f64, CamPart, DiscPart, Rollers) {
    match &h.state().spec().assembly {
        Assembly::RollerCam { center_distance, cam, disc, rollers } => (*center_distance, cam.clone(), disc.clone(), rollers.clone()),
        a => panic!("not a roller cam: {a:?}"),
    }
}

#[test]
fn a_roller_cam_has_its_own_page() {
    let mut h = open([1480.0, 920.0], None);
    click(&mut h, "滾子凸輪組件");
    // it has no teeth
    for label in ["模數 m", "人字齒輪", "中心距模式", "左面導角"] {
        assert!(h.query_by_label(label).is_none(), "{label}");
    }
    h.get_by_label_contains("減速比 24 · 凸輪每轉一圈，圓盤轉 15°\n→ 凸輪軸心在圓盤上面 27.6 mm 高");
    for (label, v) in [("滾子數 N", 30.0), ("凸輪頭數 z1", 2.0), ("滾子節圓直徑 Dp", 190.0), ("背隙 j", 0.03)] {
        enter(&mut h, label, v);
        assert_eq!(h.state().error(), None, "{label}");
    }
    click(&mut h, "左旋");
    assert_eq!((common(&h).helix_hand, common(&h).backlash), (Hand::Left, 0.03));
    h.get_by_label_contains("減速比 15 · 凸輪每轉一圈，圓盤轉 24°");
    h.get_by_label_contains("左旋 2 頭");

    // automatic dimensions start from what they are when the user takes over
    for label in ["中心距 a", "外徑 da", "長度 L", "嵌入深度 e", "槽底間隙 c"] {
        click(&mut h, &format!("{label} 自動"));
    }
    let (a, cam, ..) = roller_cam(&h);
    assert_eq!((a, cam.outer_diameter, cam.length, cam.engagement, cam.clearance), (90.9, 95.0, 77.0, 6.4, 0.5));
    enter(&mut h, "槽底間隙 c", 0.8);
    enter(&mut h, "外徑 da", 90.0);
    h.get_by_label_contains("槽底 Ø75.6 · 嵌入深度 6.4 · 槽底間隙 0.8");
    // far too thin: the drawings go on with an automatic one
    enter(&mut h, "外徑 da", 30.0);
    assert!(h.state().error().unwrap().contains("凸輪外徑 30 太小"));
    h.get_by_label("(示意，參數有誤)");
    enter(&mut h, "外徑 da", 90.0);
    for label in ["心軸孔", "方形", "右軸", "右肩部", "徑向止付螺絲孔"] {
        click(&mut h, label);
    }
    let (_, cam, ..) = roller_cam(&h);
    assert!(cam.bore.enabled && cam.bore.shape == BoreShape::Square && cam.shaft_right.is_empty() && cam.set_screw.enabled);
    assert!(cam.hub_right.enabled && cam.shaft_left.len() == 2);

    click(&mut h, "軸承盤 (從動)");
    click(&mut h, "直徑 Dd 自動");
    assert_eq!(roller_cam(&h).2.outer_diameter, 208.0);
    enter(&mut h, "直徑 Dd", 220.0);
    enter(&mut h, "厚度 T", 15.0);
    enter(&mut h, "孔數 n", 8.0);
    enter(&mut h, "孔徑 dh", 9.0);
    click(&mut h, "孔的節圓直徑 Dh 自動");
    enter(&mut h, "孔的節圓直徑 Dh", 90.0);
    h.get_by_label_contains("滾子節圓 Ø190 · 滾子孔 30 × Ø4 · 螺栓孔 8 × Ø9 於 Ø90");
    click(&mut h, "螺栓孔");
    click(&mut h, "左軸");
    let (.., disc, _) = roller_cam(&h);
    assert_eq!((disc.outer_diameter, disc.thickness, disc.bolts.count, disc.bolts.enabled), (220.0, 15.0, 8, false));
    assert_eq!(disc.shaft_left.len(), 1);

    click(&mut h, "滾子");
    for (label, v) in [("滾子直徑 d", 13.0), ("寬度 w", 12.0), ("導角 C", 0.8)] {
        enter(&mut h, label, v);
    }
    click(&mut h, "軸徑 ds 自動");
    click(&mut h, "與圓盤的間隙 g 自動");
    enter(&mut h, "軸徑 ds", 5.0);
    enter(&mut h, "與圓盤的間隙 g", 0.6);
    h.get_by_label_contains("軸 Ø5 × 27.6 · 到圓盤的間隙 0.6 · 導角 0.8");
    let r = roller_cam(&h).3;
    assert_eq!((r.diameter, r.width, r.chamfer, r.stud_diameter, r.gap), (13.0, 12.0, 0.8, 5.0, 0.6));
    assert_eq!(h.state().error(), None);
    click(&mut h, "產生滾子");
    assert!(!roller_cam(&h).3.enabled);
    h.get_by_label("滾子 (不產生)");
    h.get_by_label_contains("模型就緒：2 個零件");
}

#[test]
fn bolt_holes_of_a_disc_fit_between_bore_and_rollers() {
    let mut spec = example(AssemblyKind::RollerCam);
    if let Assembly::RollerCam { disc, rollers, cam, .. } = &mut spec.assembly {
        (cam.shaft_left, cam.shaft_right) = (Vec::new(), Vec::new());
        (rollers.count, rollers.circle_diameter) = (12, 60.0);
        disc.bolts = BoltCircle::default();
        disc.bore.size = 36.0;
    }
    let mut h = open([1480.0, 920.0], Some(spec));
    click(&mut h, "軸承盤 (從動)");
    click(&mut h, "螺栓孔");
    let bolts = roller_cam(&h).2.bolts;
    assert!(bolts.enabled && bolts.diameter < 6.6 && bolts.diameter > 2.0, "{bolts:?}");
}

/// What both kinds of strain wave gears have.
fn wave(h: &Harness<'static, App>) -> (WaveProfile, Flexspline, CircularSpline) {
    match &h.state().spec().assembly {
        Assembly::StrainWave { profile, flexspline, circular_spline, .. }
        | Assembly::StrainWaveLite { profile, flexspline, circular_spline, .. } => (profile.clone(), flexspline.clone(), circular_spline.clone()),
        a => panic!("not a strain wave gear: {a:?}"),
    }
}

/// Switches these fields from automatic to given values and enters them.
fn enter_all(h: &mut Harness<'static, App>, values: &[(&str, f64)]) {
    for (label, v) in values {
        click(h, &format!("{label} 自動"));
        enter(h, label, *v);
        assert_eq!(h.state().error(), None, "{label}");
    }
}

/// The page of the example, but with room for a bearing instead of a bearing, so that there is less to build.
fn open_strain_wave() -> Harness<'static, App> {
    let mut spec = example(AssemblyKind::StrainWave);
    if let Assembly::StrainWave { bearing, .. } = &mut spec.assembly {
        bearing.mode = FlexBearingMode::Reserve;
    }
    open([1480.0, 920.0], Some(spec))
}

#[test]
fn a_strain_wave_gear_has_its_own_page() {
    let mut h = open_strain_wave();
    for label in ["螺旋角 β", "人字齒輪", "中心距模式", "左面導角", "轉位係數 x"] {
        assert!(h.query_by_label(label).is_none(), "{label}");
    }
    h.get_by_label_contains("減速比 50 · 剛輪 102 齒 · 柔輪節圓直徑 50 mm\n→ 波產生器每轉一圈，柔輪反方向轉 7.2°");
    h.get_by_label_contains("約 31.1% 的齒 (31 齒) 同時嚙合");
    click(&mut h, "漸開線");
    h.get_by_label_contains("約 10% 的齒 (10 齒) 同時嚙合");
    click(&mut h, "S 形");
    for (label, v) in [("柔輪齒數 z1", 120.0), ("齒寬 b", 9.0), ("背隙 j", 0.01)] {
        enter(&mut h, label, v);
        assert_eq!(h.state().error(), None, "{label}");
    }
    h.get_by_label_contains("減速比 60 · 剛輪 122 齒 · 柔輪節圓直徑 60 mm");
    assert!(h.query_by_label("壓力角 α").is_none());
    click(&mut h, "漸開線");
    enter(&mut h, "壓力角 α", 25.0);
    let c = common(&h);
    assert_eq!((c.face_width, c.backlash, c.pressure_angle, wave(&h).0.form), (9.0, 0.01, 25.0, WaveForm::Involute));
    click(&mut h, "進階：齒高、變形量與圓角係數");
    for (label, v) in [("齒冠係數 ha*", 0.6), ("頂隙係數 c*", 0.25), ("變形係數 w*", 0.95), ("齒根圓角係數 ρ*", 0.2)] {
        enter(&mut h, label, v);
        assert_eq!(h.state().error(), None, "{label}");
    }
    let p = wave(&h).0;
    assert_eq!((p.addendum, p.clearance, p.deflection, p.root_fillet), (0.6, 0.25, 0.95, 0.2));
    click(&mut h, "恢復預設值 (0.7 / 0.2 / 1.0 / 0.3)");
    assert_eq!(wave(&h).0, WaveProfile { form: WaveForm::Involute, ..Default::default() });
    click(&mut h, "S 形");
    assert_eq!(wave(&h).0, WaveProfile::default());
}

#[test]
fn every_dimension_of_a_flexspline_can_be_set() {
    let mut h = open_strain_wave();
    enter(&mut h, "柔輪齒數 z1", 120.0);
    enter_all(&mut h, &[("內徑 Di", 57.4), ("筒壁厚度 t", 0.5), ("長度 L", 55.0), ("底厚 tb", 0.9), ("底部圓角 R", 2.0), ("凸台直徑 Df", 38.0), ("凸台厚度 Tf", 5.0)]);
    let f = wave(&h).1;
    assert_eq!((f.inner_diameter, f.wall_thickness, f.length, f.bottom_thickness), (57.4, 0.5, 55.0, 0.9));
    assert_eq!((f.fillet, f.flange_diameter, f.flange_thickness), (2.0, 38.0, 5.0));
    enter(&mut h, "孔數 n", 8.0);
    enter(&mut h, "孔徑 dh", 3.0);
    h.get_by_label_contains("節圓 Ø60 · 內徑 Ø57.4 · 筒壁 0.5 · 肩部 Ø");
    h.get_by_label_contains("螺栓孔 8 × Ø3 於 Ø");
    click(&mut h, "輸出軸");
    assert_eq!(wave(&h).1.shaft.len(), 1);
    click(&mut h, "心軸孔");
    assert!(!wave(&h).1.bore.enabled);

    // ---- a hat has a brim instead of a bore and a shaft, a tube has no bottom at all
    click(&mut h, "禮帽形");
    let f = wave(&h).1;
    assert_eq!((f.bottom, f.flange_diameter, f.flange_thickness, f.bolts.circle_diameter), (FlexBottom::Hat, 0.0, 0.0, 0.0));
    assert!(h.query_by_label("輸出軸").is_none());
    enter_all(&mut h, &[("帽緣厚度 Tf", 3.5), ("帽緣寬度 Wf", 12.0)]);
    click(&mut h, "筒形");
    for label in ["肩部", "底厚 tb", "底部圓角 R", "帽緣寬度 Wf"] {
        assert!(h.query_by_label(label).is_none(), "{label}");
    }
    click(&mut h, "杯形");
    assert_eq!(wave(&h).1.bottom, FlexBottom::Cup);
}

#[test]
fn circular_spline_wave_generator_and_bearing_have_their_own_tabs() {
    let mut h = open_strain_wave();
    enter(&mut h, "柔輪齒數 z1", 120.0);
    click(&mut h, "剛輪");
    enter_all(&mut h, &[("寬度 b2", 10.0), ("外徑 Do", 90.0), ("孔的節圓直徑 Dh", 75.0)]);
    enter(&mut h, "孔數 n", 12.0);
    let r = wave(&h).2;
    assert_eq!((r.width, r.outer_diameter, r.bolts.count, r.bolts.circle_diameter), (10.0, 90.0, 12, 75.0));

    // ---- the wave generator and its bearing
    let drive = |h: &Harness<'static, App>| match &h.state().spec().assembly {
        Assembly::StrainWave { generator, bearing, .. } => (generator.clone(), bearing.clone()),
        a => panic!("not a strain wave gear: {a:?}"),
    };
    click(&mut h, "波產生器 (主動)");
    enter_all(&mut h, &[("厚度 w1", 9.0)]);
    click(&mut h, "右肩部");
    assert!(drive(&h).0.width == 9.0 && drive(&h).0.hub_right.enabled);
    click(&mut h, "柔性軸承");
    h.get_by_label("柔性軸承 (不產生)");
    h.get_by_label_contains("模型就緒：3 個零件");
    enter_all(&mut h, &[("內徑 di", 40.0), ("寬度 Bw", 9.0), ("鋼珠直徑 Dw", 5.0)]);
    click(&mut h, "鋼珠數量 N 自動");
    enter(&mut h, "鋼珠數量 N", 19.0);
    let b = drive(&h).1;
    assert_eq!((b.inner_diameter, b.width, b.ball_diameter, b.ball_count), (40.0, 9.0, 5.0, 19));
    h.get_by_label_contains("內徑 Ø40 · 鋼珠 19 × Ø5");
    click(&mut h, "產生軸承");
    assert!(h.query_by_label("柔性軸承 (不產生)").is_none());
    h.get_by_label_contains("模型就緒：24 個零件");
    click(&mut h, "不用軸承");
    assert_eq!(drive(&h).1.mode, FlexBearingMode::None);
    assert!(h.query_by_label("鋼珠直徑 Dw").is_none());
}

#[test]
fn the_flexspline_gets_a_shoulder_for_a_bearing() {
    for (kind, name, other) in [
        (AssemblyKind::StrainWave, "6805", ("6804   20 × 32 × 7", [20.0, 7.0])),
        (AssemblyKind::StrainWaveLite, "6806", ("6905   25 × 42 × 9", [25.0, 9.0])),
    ] {
        let mut h = open([1480.0, 920.0], Some(example(kind)));
        let shoulder = |h: &Harness<'static, App>| wave(h).1.shoulder;
        // the usual one is that of the largest bearing with enough room
        h.get_by_label_contains(&format!("(裝 {name})"));
        click(&mut h, &format!("自動 ({name})"));
        click(&mut h, other.0);
        let s = shoulder(&h);
        assert_eq!([s.diameter, s.length], other.1, "{}", kind.key());
        h.get_by_label_contains(&format!("肩部 Ø{} × {} (裝 {})", other.1[0], other.1[1], &other.0[..4]));
        // back to automatic, and then every dimension by itself
        click(&mut h, &other.0[..4]);
        click(&mut h, "自動");
        assert_eq!([shoulder(&h).diameter, shoulder(&h).length], [0.0; 2]);
        enter_all(&mut h, &[("肩部直徑 D2", 23.0), ("肩部長度 L2", 6.5), ("墊高圈直徑 Dr", 26.0), ("墊高圈高度 hr", 0.5)]);
        let s = shoulder(&h);
        assert_eq!([s.diameter, s.length, s.spacer.diameter, s.spacer.height], [23.0, 6.5, 26.0, 0.5]);
        h.get_by_label("自訂尺寸");
        click(&mut h, "墊高圈");
        assert!(!shoulder(&h).spacer.enabled && h.query_by_label("墊高圈直徑 Dr").is_none());
        click(&mut h, "肩部");
        assert!(!shoulder(&h).enabled && h.query_by_label("肩部直徑 D2").is_none());
        // the brim of a hat can have one as well, but of another size
        click(&mut h, "肩部");
        click(&mut h, "禮帽形");
        assert_eq!(shoulder(&h), Shoulder { enabled: true, spacer: Spacer { enabled: false, ..Default::default() }, ..Default::default() });
        assert!(h.query_by_label("肩部直徑 D2").is_some());
    }
}

#[test]
fn a_simple_strain_wave_gear_has_its_own_page() {
    let mut h = open([1480.0, 920.0], Some(example(AssemblyKind::StrainWaveLite)));
    h.get_by_label_contains("減速比 30 · 剛輪 62 齒 · 柔輪節圓直徑 60 mm\n→ 轉臂每轉一圈，柔輪反方向轉 12°");
    let drive = |h: &Harness<'static, App>| match &h.state().spec().assembly {
        Assembly::StrainWaveLite { arm, bearings, .. } => (arm.clone(), bearings.clone()),
        a => panic!("not a simple strain wave gear: {a:?}"),
    };
    // ---- the arm
    click(&mut h, "轉臂 (主動)");
    enter_all(&mut h, &[("全長 La", 52.0), ("寬度 Wa", 16.0), ("厚度 ta", 5.0), ("軸銷直徑 ds", 7.9), ("軸銷長度 Ls", 6.8), ("墊高圈直徑 Dr", 11.0), ("墊高圈高度 hr", 0.8)]);
    let a = drive(&h).0;
    assert_eq!((a.length, a.width, a.thickness, a.seat_diameter, a.pin_length), (52.0, 16.0, 5.0, 7.9, 6.8));
    assert_eq!((a.spacer.diameter, a.spacer.height), (11.0, 0.8));
    h.get_by_label_contains("寬 16 · 軸銷 2 × Ø7.9 × 6.8 · 中心距 36.7");
    click(&mut h, "圓盤");
    let a = drive(&h).0;
    assert_eq!((a.shape, a.length), (ArmShape::Disc, 0.0));
    assert!(h.query_by_label("寬度 Wa").is_none());
    enter_all(&mut h, &[("圓盤直徑 La", 50.0)]);
    click(&mut h, "孔");
    assert!(drive(&h).0.seat == Seat::Hole && h.query_by_label("軸銷長度 Ls").is_none());
    enter(&mut h, "孔徑 ds", 8.0);
    h.get_by_label_contains("孔 2 × Ø8 · 中心距 36.7");
    click(&mut h, "右肩部");
    click(&mut h, "右軸");
    let a = drive(&h).0;
    assert!(a.hub_right.enabled && a.shaft_right.len() == 1 && a.thickness == 5.0);

    // ---- the bearings
    click(&mut h, "兩個軸承");
    h.get_by_label_contains("外徑最多 29.25 mm");
    h.get_by_label_contains("型號 608 · 內徑 Ø8");
    click(&mut h, "自動 (608)");
    click(&mut h, "6000   10 × 26 × 8");
    let b = drive(&h).1;
    assert_eq!([b.inner_diameter, b.outer_diameter, b.width], [10.0, 26.0, 8.0]);
    h.get_by_label_contains("型號 6000 · 內徑 Ø10");
    for (label, v) in [("內徑 di", 9.0), ("外徑 De", 25.0), ("寬度 Bw", 7.5)] {
        enter(&mut h, label, v);
        assert_eq!(h.state().error(), None, "{label}");
    }
    h.get_by_label("自訂尺寸");
    let b = drive(&h).1;
    assert_eq!([b.inner_diameter, b.outer_diameter, b.width], [9.0, 25.0, 7.5]);
    // too large: they would touch each other
    enter(&mut h, "外徑 De", 31.0);
    assert!(h.state().error().unwrap().contains("29.25"), "{:?}", h.state().error());
    h.get_by_label("(示意，參數有誤)");
    enter(&mut h, "外徑 De", 25.0);
    click(&mut h, "只留空間");
    assert!(!drive(&h).1.enabled);
    h.get_by_label("一般軸承 (不產生)");
    h.get_by_label_contains("模型就緒：3 個零件");
}

#[test]
fn the_dialog_tells_agents_how_to_start_this_program() {
    let mut h = open([1480.0, 920.0], None);
    click(&mut h, "AI agent…");
    let exe = std::env::current_exe().unwrap().display().to_string();
    h.get_by_label_contains(&serde_json::to_string(&exe).unwrap());
    h.get_by_label_contains(&format!("claude mcp add --scope user gear-gen -- \"{exe}\" mcp"));
    for (button, text) in ["複製設定", "複製指令"].iter().zip(gear_gen::agent::connection()) {
        h.get_by_label(button).click();
        h.step();
        let copied = |c: &egui::OutputCommand| matches!(c, egui::OutputCommand::CopyText(t) if *t == text);
        assert!(h.output().platform_output.commands.iter().any(copied), "{button}");
    }
    click(&mut h, "關閉");
    assert!(h.query_by_label("關閉").is_none());
}

#[test]
fn an_impossible_gear_shows_the_error_and_blocks_export() {
    let mut spec = example(AssemblyKind::Single);
    if let Assembly::Single { gear } = &mut spec.assembly {
        gear.bore.size = 80.0;
    }
    let mut h = open([1480.0, 920.0], Some(spec));
    assert!(h.state().error().is_some());
    let out = std::env::temp_dir().join(format!("gear-gen-gui-bad-{}.step", std::process::id()));
    h.state_mut().export_to(&out);
    settle(&mut h);
    h.get_by_label("無法匯出：請先修正參數錯誤");
    assert!(!out.exists());
}

#[test]
fn values_from_a_file_are_never_changed_silently() {
    // out of range for the inputs, so the calculation has to complain instead
    let mut spec = example(AssemblyKind::Single);
    spec.common.pressure_angle = 60.0;
    spec.common.backlash = 7.5;
    if let Assembly::Single { gear } = &mut spec.assembly {
        gear.teeth = 500;
        gear.bore.size = 0.01;
    }
    let h = open([1480.0, 920.0], Some(spec.clone()));
    assert!(h.state().error().is_some());
    assert_eq!(*h.state().spec(), spec);
}

/// Left button: turn, right button: move, wheel: nearer, double click: as at the beginning.
#[test]
fn the_mouse_turns_and_moves_the_model() {
    use egui::{vec2, Event, Modifiers, PointerButton as Button};
    let mut h = open([1480.0, 920.0], Some(example(AssemblyKind::Single)));
    let (at, way) = (egui::pos2(740.0, 380.0), vec2(14.0, 8.0));
    let press = |pos, button, pressed| Event::PointerButton { pos, button, pressed, modifiers: Modifiers::NONE };
    let frame = |h: &mut Harness<'static, App>, events: &[Event]| {
        h.input_mut().events.extend_from_slice(events);
        h.step();
    };
    let drag = |h: &mut Harness<'static, App>, button| {
        frame(h, &[Event::PointerMoved(at)]);
        frame(h, &[press(at, button, true)]);
        (1..=5).for_each(|i| frame(h, &[Event::PointerMoved(at + way * i as f32)]));
        frame(h, &[press(at + way * 5.0, button, false)]);
    };
    let (unit, source) = (egui::MouseWheelUnit::Line, egui::MouseWheelSource::Wheel);
    let wheel = Event::MouseWheel { unit, delta: vec2(0.0, 3.0), phase: egui::TouchPhase::Move, source, modifiers: Modifiers::NONE };
    // points of the 3D view, and how many of them differ [%]
    let view = |h: &mut Harness<'static, App>| -> Vec<[u8; 4]> {
        h.run_steps(30);
        let picture = h.render().unwrap();
        (400..1090).step_by(3).flat_map(|x| (100..660).step_by(3).map(move |y| (x, y))).map(|(x, y)| picture.get_pixel(x, y).0).collect()
    };
    let differ = |a: &[[u8; 4]], b: &[[u8; 4]]| {
        let far = |(p, q): &(&[u8; 4], &[u8; 4])| (0..3).any(|i| p[i].abs_diff(q[i]) > 16);
        100.0 * a.iter().zip(b).filter(far).count() as f64 / a.len() as f64
    };
    let first = view(&mut h);
    drag(&mut h, Button::Primary);
    let turned = view(&mut h);
    drag(&mut h, Button::Secondary);
    let moved = view(&mut h);
    frame(&mut h, &[Event::PointerMoved(at), wheel]);
    let nearer = view(&mut h);
    let changes = [differ(&first, &turned), differ(&turned, &moved), differ(&moved, &nearer)];
    assert!(changes.iter().all(|c| *c > 5.0), "{changes:?}");
    let click = [press(at, Button::Primary, true), press(at, Button::Primary, false)];
    frame(&mut h, &[click.clone(), click].concat());
    assert!(differ(&first, &view(&mut h)) < 0.1);
}

#[test]
fn exports_both_formats() {
    let dir = std::env::temp_dir().join(format!("gear-gen-gui-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut h = open([1480.0, 920.0], Some(example(AssemblyKind::RollerCam)));
    click(&mut h, "各零件分開存檔");
    h.state_mut().export_to(&dir.join("cam.step"));
    settle(&mut h);
    h.get_by_label_contains("已匯出 3 個檔案");
    // of a strain wave gear the round flexspline alone
    let label = "只輸出柔輪（正圓，未變形）";
    for kind in [AssemblyKind::StrainWave, AssemblyKind::StrainWaveLite] {
        let mut h = open([1480.0, 920.0], Some(example(kind)));
        click(&mut h, label);
        let file = dir.join(format!("{}.step", kind.key()));
        h.state_mut().export_to(&file);
        settle(&mut h);
        h.get_by_label_contains("已匯出 1 個檔案");
        let text = std::fs::read_to_string(&file).unwrap();
        assert_eq!((text.matches("MANIFOLD_SOLID_BREP").count(), text.contains("NEXT_ASSEMBLY_USAGE")), (1, false));
    }
    let mut h = open([1480.0, 920.0], Some(example(AssemblyKind::Pair)));
    assert!(h.query_by_label(label).is_none());
    let step = dir.join("pair.step");
    h.state_mut().export_to(&step);
    settle(&mut h);
    h.get_by_label_contains("已匯出 1 個檔案");
    assert!(std::fs::read_to_string(&step).unwrap().starts_with("ISO-10303-21;"));
    click(&mut h, "STL (.stl)");
    let stl = dir.join("pair.stl");
    h.state_mut().export_to(&stl);
    settle(&mut h);
    let data = std::fs::read(&stl).unwrap();
    let n = u32::from_le_bytes(data[80..84].try_into().unwrap()) as usize;
    assert_eq!(data.len(), 84 + 50 * n);
    std::fs::remove_dir_all(&dir).unwrap();
}
