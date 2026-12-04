import base64,json,zlib

def encode(packet):
    data=json.dumps(packet,separators=(',',':')).encode()
    return json.dumps({'compressed_zlib':base64.b64encode(zlib.compress(data,1)).decode()},separators=(',',':'))

def decode(packet):
    if 'compressed_zlib' not in packet:return packet
    compressed=base64.b64decode(packet['compressed_zlib'],validate=True)
    if len(compressed)>4*1024*1024:raise ValueError('Compressed packet too large')
    decoder=zlib.decompressobj();data=decoder.decompress(compressed,16*1024*1024+1)
    if len(data)>16*1024*1024 or not decoder.eof:raise ValueError('Packet too large or incomplete')
    return json.loads(data)
