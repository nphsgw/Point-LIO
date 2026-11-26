"""Stream S9 against odom.bin, and S8 inputs against actual S7 outputs."""
import struct
import sys
import trace_format as tf
from check_trace_sources import from_sec, require


def check(trace_path, odom_path):
    outputs=updates=not_called=unselected=0
    with open(trace_path,'rb') as trace,open(odom_path,'rb') as odom:
        require(tf.read_header(trace)['mode']==0,'S8/S9 requires full trace')
        n=None;initial_n=None;next_pid=0;state_hash=None
        world=bytearray();near=bytearray();inlet=None
        while True:
            stage,kind,call,frame,grp,size=struct.unpack('<BBIIII',tf.exact(trace,18))
            p=tf.exact(trace,size)
            if stage==255:break
            if (stage,kind)==(2,3):world.clear();near.clear()
            elif stage==7:
                if kind==1:initial_n=tf.decode_payload(stage,kind,p)['n']
                else:
                    d=tf.decode_payload(stage,kind,p,initial_n)
                    if d['created']:next_pid=d['first_pid']+d['inserted']
            elif (stage,kind)==(13,1):
                d=tf.decode_payload(stage,kind,p);n=d['n'];unselected+=not d['selected']
            elif (stage,kind)==(13,2):
                d=tf.decode_payload(stage,kind,p,n,s7_pw_bytes=True);state_hash=d['state_hash']
                # Hash the wire bytes before conversion to Python floats can change NaN bits.
                world.extend(d['pw_bytes'])
                for point in d['details']:
                    ids=point['near'];near.extend(struct.pack('<B'+'I'*len(ids),len(ids),*ids))
            elif stage==14:
                d=tf.decode_payload(stage,kind,p)
                require(d['state_hash']==state_hash,'S9 state hash differs from last S7')
                require((d['sec'],d['nsec'])==from_sec(d['time']),'S9 rounded timestamp')
                expected=struct.pack('<II7d',d['sec'],d['nsec'],*d['pos'],*d['q'])
                row=tf.exact(odom,8+43*8)
                require(row[:64]==expected,'S9 timestamp/pose differs from odom.bin')
                outputs+=1
            elif stage==15:
                if kind==1:
                    inlet=tf.decode_payload(stage,kind,p)
                    point_count=len(world)//tf.PW_SIZE
                    require(inlet['called']==(point_count>4),'S8 called threshold')
                    if inlet['called']:
                        require(inlet['n']==point_count,'S8 point count differs from S7')
                        require(inlet['points_hash']==tf.xxhash64(world),'S8 world hash differs from S7')
                        require(inlet['near_hash']==tf.xxhash64(near),'S8 near hash differs from S7')
                    else:not_called+=1
                else:
                    d=tf.decode_payload(stage,kind,p,inlet['n'])
                    require(d['first_pid']==next_pid,'S8 first pid is not contiguous')
                    next_pid+=len(d['indices']);updates+=1
        require(not odom.read(1),'odom.bin has outputs missing from S9')
    require(outputs>0,'zero S9 comparisons')
    require(outputs==updates+not_called,'S9/S8 frame counts differ')
    return outputs,updates,not_called,unselected


if __name__=='__main__':
    try:
        if len(sys.argv)!=3:raise ValueError('usage: check_s8_s9.py trace.bin odom.bin')
        print('S9 outputs, S8 updates, S8 not called, unselected S7:',check(*sys.argv[1:]))
    except (ValueError,OSError,struct.error) as e:
        print('S8/S9: '+str(e),file=sys.stderr);sys.exit(1)
