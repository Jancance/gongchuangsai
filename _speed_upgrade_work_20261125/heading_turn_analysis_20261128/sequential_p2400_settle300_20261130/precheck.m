here=fileparts(mfilename('fullpath'));
T=readtable(fullfile(here,'trace.csv'));
baseline=settled(T,700);
trial=settled(T,300);
assert(T.rpm(baseline)==0 && T.rpm(trial)==0);
delta=T.tick_ms(baseline)-T.tick_ms(trial);
assert(delta>=300 && delta<=500);
fprintf('TMQ replay 700 ms confirmation: %d ms, error %.3f deg\n',T.tick_ms(baseline),T.remaining_mdeg(baseline)/1000);
fprintf('TMQ replay 300 ms confirmation: %d ms, error %.3f deg\n',T.tick_ms(trial),T.remaining_mdeg(trial)/1000);
fprintf('Earlier stop request on observed trace: %d ms\n',delta);
% A rate excursion must restart confirmation, even after entering the angle window.
bad=T;
bad.rate_mdps(trial)=1100;
assert(isempty(settled(bad,300)) || settled(bad,300)>trial);

function idx=settled(T,hold_ms)
    quiet=T.remaining_mdeg<=800 & abs(T.rate_mdps)<=1000;
    began=NaN; idx=[];
    for k=1:height(T)
        if quiet(k)
            if isnan(began), began=T.tick_ms(k); end
            if T.tick_ms(k)-began>=hold_ms
                idx=k;
                return
            end
        else
            began=NaN;
        end
    end
end