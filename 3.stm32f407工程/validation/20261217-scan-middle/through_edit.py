from pathlib import Path
p=Path(__file__).resolve().parents[2]/'CHASSIS/USER/zone2_nav_path.c'
d=p.read_bytes()
start=d.index(b'    if(startup && scan.y_mm==ZONE2_QR_Y_MM && first.x_mm==scan.x_mm &&')
end=d.index(b'    inbound_count=in->count;',start)
d=d[:start]+b'    /* Retain the staging node: finish the local corner before the QR point,\r\n     * then pass the exact scan coordinate on a continuous straight segment. */\r\n'+d[end:]
assert d.count(b',side_to_north=0U;')==1
d=d.replace(b',side_to_north=0U;',b';')
assert d.count(b'(!side_to_north && in_length>=ZONE2_QR_LONG_EDGE_MM)')==1
d=d.replace(b'(!side_to_north && in_length>=ZONE2_QR_LONG_EDGE_MM)',b'(in_length>=ZONE2_QR_LONG_EDGE_MM)')
p.write_bytes(d)
# Update only the corresponding existing tuning comments, byte-for-byte.
p=p.with_name('vehicle_tuning.h');d=p.read_bytes()
for a,b in [(b'15cm',b'20cm'),(b'150mm',b'200mm'),(b'(1200,300)',b'(1200,350)'),(b'Y=300',b'Y=350'),(b'158.5mm',b'208.5mm')]:
 d=d.replace(a,b)
p.write_bytes(d)
