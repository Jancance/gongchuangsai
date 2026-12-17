% Same firmware encoder/servo units, based on read-only V12.2.9 source comparison.
base=11203.47; pulses_per_mm=400;
assert(abs((base+1.5*pulses_per_mm)-11803.47)<1e-8);
assert(abs((base+(1.5-5)*pulses_per_mm)-9803.47)<1e-8);
assert(abs((11803.47-9803.47)/pulses_per_mm-5)<1e-8);
assert(58>=0 && 58<=270 && 27>=0 && 27<=270);
assert(133>85 && 85>58);
fprintf('PASS 5 first-slot parameter/units checks; no physical model or hardware acceptance\n');
