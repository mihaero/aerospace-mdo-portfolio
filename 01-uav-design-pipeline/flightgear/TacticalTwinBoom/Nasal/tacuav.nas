# TacticalTwinBoom helper: catapult launch, start-up view + HUD.
var CAT = "/fdm/jsbsim/systems/catapult/";

var launch = func {
    if (getprop(CAT ~ "launched")) { gui.popupTip("Already launched - File > Reset (Shift+Esc) re-arms the rail", 3); return; }
    if (getprop(CAT ~ "cmd")) return;
    setprop("/controls/engines/engine[0]/throttle", 1.0);
    setprop(CAT ~ "cmd", 1);
    gui.popupTip("CATAPULT: 4.7 g rail stroke - full throttle, hold ~8 deg nose-up", 4);
};

var startup = func {
    setprop(CAT ~ "cmd", 0);
    # start in the Chase View
    var views = props.globals.getNode("/sim").getChildren("view");
    forindex (var i; views) {
        var n = views[i].getNode("name");
        if (n != nil and n.getValue() == "Chase View") {
            setprop("/sim/current-view/view-number", i);
            break;
        }
    }
    # UAV HUD on
    setprop("/sim/hud/current-path", 1);
    setprop("/sim/hud/visibility[1]", 1);
    gui.popupTip("TacticalTwinBoom on the launch rail - press Shift+L to launch", 6);
};

setlistener("/sim/signals/fdm-initialized", func { settimer(startup, 0.5); }, 0, 0);
setlistener("/sim/signals/reinit", func { setprop(CAT ~ "cmd", 0); }, 0, 0);
