function m = calc_step_metrics(t, y, y0, yref)
% Basamak (step) cevabi icin rise time, overshoot, settling time, ss error.
% t,y: basamagin basladigi andan itibaren zaman ve cikis vektorleri.
dy = yref - y0;
if abs(dy) < 1e-9
    m = struct('rise_time',NaN,'overshoot_pct',NaN,'settling_time',NaN,'ss_error',NaN);
    return;
end

frac = (y - y0)/dy;
idx10 = find(frac >= 0.1, 1, 'first');
idx90 = find(frac >= 0.9, 1, 'first');
if isempty(idx10) || isempty(idx90)
    rise_time = NaN;
else
    rise_time = t(idx90) - t(idx10);
end

if dy > 0
    overshoot = max(y) - yref;
else
    overshoot = yref - min(y);
end
overshoot_pct = max(0, overshoot/abs(dy)*100);

band = 0.02;
outside = abs(frac - 1) > band;
lastOut = find(outside, 1, 'last');
if isempty(lastOut) || lastOut == length(t)
    settling_time = t(end) - t(1);
else
    settling_time = t(lastOut+1) - t(1);
end

ss_error = yref - y(end);

m = struct('rise_time',rise_time,'overshoot_pct',overshoot_pct, ...
           'settling_time',settling_time,'ss_error',ss_error);
end
