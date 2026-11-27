% Ideal reference budget only. No fitted vehicle dynamics or firmware changes.
outdir = fileparts(mfilename('fullpath'));
V = 90; A = 180; J = 1440;
tj = A/J; ta = V/A-tj; tc = 90/V-(2*tj+ta);
d = [tj ta tj tc tj ta tj];
j = [J 0 -J 0 -J 0 J];
T = sum(d);
[angle, vf, af] = integrate_phases(d,j);
assert(abs(T-1.625)<1e-12 && abs(angle-90)<1e-9);
assert(abs(vf)<1e-9 && abs(af)<1e-9);
targets = [1.50 1.60 1.70 1.80];
names = {'cold_current_fixed','warm_healthy_current_fixed', ...
    'cold_observed_tail_1104ms','warm_observed_tail_1104ms', ...
    'hypothetical_shorter_stable_and_tail'};
prep = [1 0 1 0 0];
stable = [.7 .7 .7 .7 .1];
tail = [1 1 1.104 1.104 .1];
rows = struct([]);
for s = 1:numel(names)
    for n = 1:numel(targets)
        available = targets(n)-prep(s)-stable(s)-tail(s);
        row = struct('scenario',names{s},'target_s',targets(n), ...
            'prep_s',prep(s),'stable_s',stable(s),'terminal_tail_s',tail(s), ...
            'available_reference_s',available,'positive_budget',available>0, ...
            'same_shape_k',NaN,'same_shape_v_dps',NaN, ...
            'same_shape_a_dps2',NaN,'same_shape_j_dps3',NaN, ...
            'necessary_v_dps',NaN,'necessary_a_dps2',NaN, ...
            'necessary_j_dps3',NaN,'integrated_angle_deg',NaN);
        if available > 0
            k = T/available;
            [scaled, vend, aend] = integrate_phases(d/k,j*k^3);
            assert(abs(scaled-90)<1e-8 && abs(vend)<1e-7 && abs(aend)<1e-6);
            row.same_shape_k = k;
            row.same_shape_v_dps = V*k;
            row.same_shape_a_dps2 = A*k^2;
            row.same_shape_j_dps3 = J*k^3;
            row.necessary_v_dps = 90/available;
            row.necessary_a_dps2 = 360/available^2;
            row.necessary_j_dps3 = 2880/available^3;
            row.integrated_angle_deg = scaled;
        end
        if isempty(rows), rows = row; else, rows(end+1) = row; end %#ok<SAGROW>
    end
end
result = struct('matlab_version',version,'kind','ideal_reference_budget_only', ...
    'baseline',struct('angle_deg',angle,'time_s',T,'v_dps',V,'a_dps2',A, ...
    'j_dps3',J,'phase_durations_s',d,'cold_fixed_total_s',1+T+.7+1, ...
    'warm_fixed_total_s',T+.7+1),'scenarios',rows, ...
    'limitations',{{'No motor/CAN/traction/feedback delay dynamics fitted.', ...
    '1.80s is sensitivity only, not an accepted user threshold.', ...
    'Shorter stable/tail scenario is hypothetical, not a firmware proposal.', ...
    'Necessary bounds are ideal, separate lower bounds, not jointly sufficient.', ...
    'Scaled reference loads are for this shape, not universal minima.', ...
    'Current fixed times omit extra communication transactions; observed tail is sampled.'}});
fid=fopen(fullfile(outdir,'matlab_budget.json'),'w','n','UTF-8');
assert(fid>=0); fwrite(fid,jsonencode(result),'char'); fclose(fid);
fprintf('PASS ideal 7-phase baseline: %.9f deg / %.9f s; %d budgets checked.\n',angle,T,numel(rows));
fprintf('Cold fixed total %.3fs; warm fixed total %.3fs; transactions additional.\n',1+T+.7+1,T+.7+1);

function [q,v,a]=integrate_phases(d,j)
q=0; v=0; a=0;
for i=1:numel(d)
    t=d(i); jerk=j(i);
    q=q+v*t+a*t^2/2+jerk*t^3/6;
    v=v+a*t+jerk*t^2/2;
    a=a+jerk*t;
end
end
