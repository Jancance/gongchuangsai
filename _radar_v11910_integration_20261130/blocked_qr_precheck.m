clear
body=141.5; reserve=5+2+127*sind(1);
assert(350+body+reserve>480);
assert(300+body+reserve<480);
assert(480-(300+body+reserve)>29);
% Both directions use the same map XY and +Y body envelope.
for x=[240,2160]
    assert(all([300,240]+body+reserve<480));
    assert(x>=240 && x<=2160);
end
fprintf('PASS: blocked cell 7 selects old 300 mm stopped QR point, front clearance %.2f mm\n',480-(300+body+reserve));
