import socket, struct, time, json, sys
s=socket.socket(socket.AF_PACKET,socket.SOCK_RAW,socket.htons(0x0800));s.settimeout(1)
end=time.monotonic()+float(sys.argv[1]); count=0
with open(sys.argv[2],"w") as out:
 while time.monotonic()<end:
  try: packet,addr=s.recvfrom(65535)
  except socket.timeout: continue
  received=time.time_ns()/1000000
  if len(packet)<42 or packet[12:14]!=b"\x08\x00":continue
  ip=packet[14:]; ihl=(ip[0]&15)*4
  if ip[9]!=17 or socket.inet_ntoa(ip[12:16])!="192.168.1.125":continue
  udp=ip[ihl:]; src,dst,n,check=struct.unpack("!HHHH",udp[:8])
  if dst!=8086:continue
  data=udp[8:n]
  out.write(json.dumps({"received_ms":received,"src_port":src,"packet":data.hex()})+"\n");out.flush();count+=1
print("captured",count,"bench UDP packets",flush=True)
