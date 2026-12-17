from pathlib import Path
p=Path(__file__).resolve().parents[2]/'CHASSIS/USER/zone2_nav_path.c';d=p.read_bytes()
old=b'    /* Retain the staging node: finish the local corner before the QR point,'
new='''    if(!startup && first.x_mm!=scan.x_mm) {
        const float side=scan.x_mm-copysignf(160.0f,first.x_mm-scan.x_mm);
        /* The grid-center resume starts below QR. Turn before QR, then join
         * the selected lateral departure with the same tangent at the scan. */
        in->count--;
        if(!append(in,(FusionPoint){side,geometry->actual.y_mm}) ||
           !append(in,(FusionPoint){side,scan.y_mm}) ||
           !append(in,scan))return ZONE2_NAV_CAPACITY;
    }
'''.replace('\n','\r\n').encode('ascii')+old
assert d.count(old)==1;d=d.replace(old,new);p.write_bytes(d)
