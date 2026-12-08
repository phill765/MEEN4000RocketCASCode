% First North Campus Drive Flight Computer Test
clear, close all, clc

flightCompData = readmatrix("NCDTest1.csv");
phoneLocationData = readmatrix("NCDTest1Phone/Location.csv");

phoneTime = phoneLocationData(:, 1);
phoneAltData = phoneLocationData(:, 4);

fcTime = flightCompData(:, 1);
fcTime = fcTime - fcTime(1);

fcBAlt = flightCompData(:, 4);
fcGPSAlt = flightCompData(:, 17);

hold on
indexStart = 30;
phoneTime = phoneTime + 26;
plot(fcTime(indexStart:end), fcBAlt(indexStart:end))
plot(fcTime(indexStart:end), fcGPSAlt(indexStart:end))
plot(phoneTime, phoneAltData)

xlim([30, 75])

legend("Barometer", "Flight GPS", "Phone GPS")
xlabel("Time (s)")
ylabel("Altitude (m)")
title("Altitude Comparison Flight Computer VS Phone")