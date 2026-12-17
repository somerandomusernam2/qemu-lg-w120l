"""Offline regression from W120L10i's initial PeerMessage exchange."""
import lgwire as w
from airphone import crc

def exercise(first):
    out=[]
    peer=w.Protocol(out.append,lambda *args:None,first)
    peer.start()
    def unpack(frame):
        n,i=w.read(frame)
        assert n==len(frame)-i
        return w.parse(frame[i:])
    assert w.one(w.parse(w.one(unpack(out[0]),7)),3)==int(first)
    buf=bytearray()
    def feed(data):
        for b in data:
            buf.append(b)
            peer.consume(buf)
        assert not buf
    feed(bytes.fromhex('0e0806220620ea8aaddc0642020801'))
    assert peer.accepted and not peer.sent
    feed(bytes.fromhex('480805220620eb8aaddc063a3c0890ad8002121130303a30303a38333a35323a41333a3139180120012801321c0a17637269746963616c5f7570646174655f76657273696f6e120131'))
    assert peer.sent
    props=w.parse(w.one(unpack(out[-1]),6))[1]
    values={w.one(w.parse(p),2):w.one(w.parse(p),4) for p in props}
    assert all(w.one(w.parse(p),1)==b'qpair_pref' for p in props)
    assert values[b'device_name']==b'Offline Phone'
    assert values[b'bluetooth_address']==w.ADDRESS.encode()
    ack=w.pb((1,2),(4,w.pb((1,31),(5,peer.identity_id))))
    feed(w.var(len(ack))+ack)
    assert peer.identity_id in peer.acks
    feed(bytes.fromhex('2e0804220620e88aaddc0632220a200a0a71706169725f70726566120e69735f6f6e63655f70616972656418012801'))
    assert peer.properties['qpair_pref/is_once_paired']==1

if __name__=='__main__':
    assert crc(bytes.fromhex('033f01'))==0x1c
    exercise(True)
    exercise(False)
    print('LG initial and reconnect messages, fragmented input, ACK and RFCOMM CRC passed')
