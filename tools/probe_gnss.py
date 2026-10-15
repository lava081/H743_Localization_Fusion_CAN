#!/usr/bin/env python3
"""Read-only UBX polls over GNSS USB. Does not send configuration writes."""
import argparse,json,os,select,struct,termios,time
from pathlib import Path

def packet(cls,msg,payload=b''):
    body=bytes((cls,msg))+struct.pack('<H',len(payload))+payload
    ca=cb=0
    for b in body:ca=(ca+b)&255;cb=(cb+ca)&255
    return b'\xb5\x62'+body+bytes((ca,cb))
def frames(data):
    while True:
        at=data.find(b'\xb5\x62')
        if at<0:return [],data[-1:]
        data=data[at:]
        if len(data)<8:return [],data
        size=struct.unpack_from('<H',data,4)[0]
        if size>16000:data=data[2:];continue
        if len(data)<size+8:return [],data
        body=data[2:size+6];ca=cb=0
        for b in body:ca=(ca+b)&255;cb=(cb+ca)&255
        if data[size+6:size+8]!=bytes((ca,cb)):data=data[2:];continue
        return [(data[2],data[3],bytes(data[6:size+6]))],data[size+8:]
def probe(port):
    fd=os.open(port,os.O_RDWR|os.O_NOCTTY|os.O_NONBLOCK)
    try:
        attrs=termios.tcgetattr(fd);attrs[0]=attrs[1]=attrs[3]=0
        attrs[2]=termios.B115200|termios.CS8|termios.CREAD|termios.CLOCAL
        attrs[4]=attrs[5]=termios.B115200
        attrs[6][termios.VMIN]=attrs[6][termios.VTIME]=0
        termios.tcsetattr(fd,termios.TCSANOW,attrs)
        requests=[(10,4,b''),(10,0x36,b''),(1,7,b''),(1,0x3c,b''),(1,0x35,b''),
                  (6,0x71,b''),(6,0,b'\x01'),(6,0,b'\x02')]
        keys=[0x20910300,0x209102ff,0x20910360,0x209102ce,0x2091036a,0x2091031a,
              0x2091036f,0x209102d8,0x20910305,0x10750004]
        requests += [(6,0x8b,bytes((0,0,0,0))+struct.pack('<I',key)) for key in keys]
        for cls,msg,payload in requests:
            outgoing=packet(cls,msg,payload);deadline=time.monotonic()+1
            while outgoing:
                if time.monotonic()>deadline:raise TimeoutError('USB query write timed out')
                if not select.select([],[fd],[],.05)[1]:continue
                try:sent=os.write(fd,outgoing)
                except BlockingIOError:continue
                outgoing=outgoing[sent:]
            time.sleep(.01)
        end=time.monotonic()+3;data=b'';found={}
        while time.monotonic()<end:
            if select.select([fd],[],[],.1)[0]:data+=os.read(fd,16384)
            while True:
                batch,new=frames(data)
                data=new
                if not batch:break
                for cls,msg,body in batch:
                    key=f'{cls:02x}-{msg:02x}'
                    if cls==6 and msg==0 and body:key+=f'-port{body[0]}'
                    if cls==6 and msg==0x8b and len(body)>=8:key+=f'-{struct.unpack_from("<I",body,4)[0]:08x}'
                    found[key]=body.hex()
        decoded={}
        for key,raw in found.items():
            b=bytes.fromhex(raw)
            if key=='0a-04':decoded['version']=[x.decode('ascii','replace') for x in [b[:30].rstrip(b'\0'),b[30:40].rstrip(b'\0')]]+[b[i:i+30].rstrip(b'\0').decode('ascii','replace') for i in range(40,len(b),30)]
            if key=='01-07' and len(b)==92:decoded['pvt']={'fix_type':b[20],'flags':b[21],'num_sv':b[23],'hacc_m':struct.unpack_from('<I',b,40)[0]/1000,'sacc_mps':struct.unpack_from('<I',b,68)[0]/1000}
            if key=='01-3c' and len(b)==64:decoded['relative']={'flags':hex(struct.unpack_from('<I',b,60)[0]),'baseline_cm':struct.unpack_from('<i',b,20)[0],'heading_1e5deg':struct.unpack_from('<i',b,24)[0]}
            if key.startswith('06-00') and len(b)==20:decoded[key]={'baud':struct.unpack_from('<I',b,8)[0],'input_protocol_mask':hex(struct.unpack_from('<H',b,12)[0]),'output_protocol_mask':hex(struct.unpack_from('<H',b,14)[0])}
            if key.startswith('06-8b') and len(b)>=9:decoded[key]=int.from_bytes(b[8:],'little')
            if key=='0a-36' and len(b)>=8:
                decoded['communication_ports']=[]
                for i in range(b[1]):
                    q=b[8+i*40:48+i*40]
                    decoded['communication_ports'].append({'port_id':hex(struct.unpack_from('<H',q)[0]),
                      'tx_bytes':struct.unpack_from('<I',q,4)[0],'rx_bytes':struct.unpack_from('<I',q,12)[0],
                      'protocol_ids':list(b[4:8]),'parsed_counts':list(struct.unpack_from('<4H',q,20))})
            if key=='06-71' and len(b)==40:decoded['time_mode']=struct.unpack_from('<H',b,2)[0]&255
        return {'port':port,'decoded':decoded,'raw_ubx_payloads':found}
    finally:os.close(fd)
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('ports',nargs='+');p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    result=[probe(port) for port in a.ports]
    a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps([{'port':r['port'],**r['decoded']} for r in result],ensure_ascii=False,indent=2))
