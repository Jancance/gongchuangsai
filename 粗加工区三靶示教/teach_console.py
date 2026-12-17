"""Explicit USART6 teach commands and immutable raw-unit export. No probe access."""
import argparse,binascii,json,time
from pathlib import Path
COMMANDS={'support':1,'capture':2,'restore':3,'hands-clear':4,'stop':9,'export':8}
def packet(run,seq,cmd,ring,issued=0):
    body=f'O3T,{run},{seq},{cmd},{ring},{issued},'.encode('ascii')
    return body+f'{binascii.crc_hqx(body,0xffff):04X}\r\n'.encode('ascii')
def decode(line):
    try:
        text=line.decode('ascii').strip()
        payload,crc=text.rsplit(',',1)
        if len(crc)!=4 or int(crc,16)!=binascii.crc_hqx((payload+',').encode(),0xffff):return
        fields=payload.split(',')
        if fields[0] in ('R3S','R3A','R3H','R3P','R3E'):return fields
    except (ValueError,UnicodeError):return
def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('action',choices=COMMANDS)
    cli.add_argument('--port',required=True,help='Exclusive bridge to MCU USART6; stop the vision UART owner only at teach state 1')
    cli.add_argument('--baud',type=int,default=115200)
    cli.add_argument('--run',type=int,required=True)
    cli.add_argument('--seq',type=int,required=True,help='Strictly greater than exported command sequence')
    cli.add_argument('--ring',type=int,choices=(1,2,3),default=2)
    cli.add_argument('--supported',action='store_true',help='Operator has supported the payload and agrees to this one disable operation')
    cli.add_argument('--at-last-point',action='store_true',help='Operator confirms the same piece is stationary at recorded right point for restore')
    cli.add_argument('--hands-clear',action='store_true')
    cli.add_argument('--output',type=Path,required=True,help='New JSON path. Existing files are never overwritten.')
    args=cli.parse_args()
    if args.action=='support' and not args.supported:cli.error('support requires explicit --supported confirmation')
    if args.action=='restore' and not args.at_last_point:cli.error('restore requires explicit --at-last-point confirmation')
    if args.action=='hands-clear' and not args.hands_clear:cli.error('hands-clear requires explicit --hands-clear confirmation')
    if not 1<=args.run<=0xffffffff or not 1<=args.seq<=0xffffffff:cli.error('run/seq must be uint32 and nonzero')
    # Reserve output before opening serial. Even failed captures remain reviewable.
    with args.output.open('x',encoding='utf8') as output:
        import serial
        lines=[];records=[];complete=False
        with serial.Serial(args.port,args.baud,timeout=.1,write_timeout=1) as link:
            issued=0
            if args.action!='export':
                query=packet(args.run,args.seq,8,0)
                if link.write(query)!=len(query):raise OSError('short status query')
                deadline=time.monotonic()+2
                while time.monotonic()<deadline:
                    status=decode(link.readline())
                    if status and status[0]=='R3S' and int(status[1])==args.run:
                        issued=int(status[9]);break
                if not issued:raise RuntimeError('no fresh MCU status; no mechanical command sent')
            request=packet(args.run,args.seq,COMMANDS[args.action],args.ring,issued)
            if link.write(request)!=len(request):raise OSError('short command write; never retry automatically')
            link.flush()
            if args.action!='export':
                time.sleep(.25)
                query=packet(args.run,args.seq,8,0)
                if link.write(query)!=len(query):raise OSError('short query write')
                link.flush()
            deadline=time.monotonic()+6
            while time.monotonic()<deadline:
                line=link.readline()
                if not line:continue
                item=decode(line)
                if not item:continue
                lines.append(line.decode('ascii').strip());records.append(item)
                if item[0]=='R3E':complete=True;break
        labels=[x[0] for x in records]
        complete=complete and all(labels.count(x)==1 for x in ('R3S','R3A','R3H','R3E'))
        point_rows=[x for x in records if x[0]=='R3P']
        complete=complete and len(point_rows)==9 and {(int(x[2]),int(x[3])) for x in point_rows}=={(r,s) for r in (1,2,3) for s in (1,2,3)}
        doc=dict(run=args.run,command=args.action,sequence=args.seq,complete=complete,
                 units=dict(pixel='native milli-pixel',angle='degree',stepper_raw='signed encoder code',
                            time='MCU millisecond ticks',depth='legacy 3200 virtual pulse units',
                            x_mm='existing encoder conversion, calibration pending'),
                 pixel_to_mm_calibrated=False,hardware_acceptance=False,records=records,raw_lines=lines)
        json.dump(doc,output,ensure_ascii=False,indent=2)
        print(json.dumps(doc,ensure_ascii=False,indent=2))
        if not complete:raise SystemExit('Incomplete readback saved; no automatic command retry.')
if __name__=='__main__':main()
