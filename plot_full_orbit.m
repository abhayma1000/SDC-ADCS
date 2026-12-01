function plot_full_orbit(matPath, outputDir)
arguments
    matPath (1,:) char = fullfile(pwd, "data", "full_orbit_fast_test.mat")
    outputDir (1,:) char = fullfile(pwd, "figures")
end

if ~isfolder(outputDir)
    mkdir(outputDir);
end

s = load(matPath, "tout", "yout");
t = s.tout(:);

position = get_timetable_signal(s.yout, "position_icrf");
velocity = get_timetable_signal(s.yout, "velocity_icrf");
quaternion = get_timetable_signal(s.yout, "q_b2icrf");

figure("Name", "Position ICRF", "Color", "w");
plot(t, position);
xlabel("Time (s)");
ylabel("Position (m)");
title("Position in ICRF");
legend("X", "Y", "Z", "Location", "best");
grid on;
exportgraphics(gcf, fullfile(outputDir, "position_icrf.png"), "Resolution", 150);

figure("Name", "Velocity ICRF", "Color", "w");
plot(t, velocity);
xlabel("Time (s)");
ylabel("Velocity (m/s)");
title("Velocity in ICRF");
legend("X", "Y", "Z", "Location", "best");
grid on;
exportgraphics(gcf, fullfile(outputDir, "velocity_icrf.png"), "Resolution", 150);

figure("Name", "Attitude Quaternion", "Color", "w");
plot(t, quaternion);
xlabel("Time (s)");
ylabel("Quaternion component");
title("Body-to-ICRF Attitude Quaternion");
legend("q_w", "q_x", "q_y", "q_z", "Location", "best");
grid on;
exportgraphics(gcf, fullfile(outputDir, "attitude_quaternion.png"), "Resolution", 150);
end

function values = get_timetable_signal(dataset, signalName)
for i = 1:dataset.numElements
    element = dataset{i};
    name = strtrim(string(element.Name));
    name = erase(name, ["<", ">"]);
    if name == signalName
        values = element.Values.Variables;
        return
    end
end
error("Signal <%s> was not found in yout.", signalName);
end
