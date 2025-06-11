from datetime import datetime
from json import loads, dumps
from LiDAR import LiDAR
import socket
import struct
from threading import Thread
from struct import pack, unpack

class TCPServer(Thread):
    def __init__(
            self,
            host,
            port,
            timeout=60,
            on_disconnected_callback=None,
            on_config_change_callback =None,
            on_new_data_callback = None,
            debug=True,
            ):

        self.host = host
        self.port = port
        self.timeout = timeout
        self.on_disconnected_callback = on_disconnected_callback
        self.on_config_change_callback = on_config_change_callback
        self.on_new_data_callback = on_new_data_callback
        self.debug = debug
        self.clients = []
        self.lidars_list =[]
        self.clients_lidars_map ={}
        Thread.__init__(self)

    # run by the Thread object
    def run(self):
        if self.debug:
            print(datetime.now(), 'SERVER Starting...', '\n')

        self.listen()

    def getNoClients(self):
        i1 = len(self.clients)
        i2 = len (self.lidars_list)
        print( 'clients size=',i1, 'lidars size=', i2)
        return i1
    
    def listen(self):
        # create an instance of socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)

        # bind the socket to its host and port
        self.sock.bind((self.host, self.port))
        if self.debug:
            print(datetime.now(), 'SERVER Socket Bound', self.host, self.port, '\n')

        # start listening for a client
        self.sock.listen(5)
        if self.debug:
            print(datetime.now(), 'SERVER Listening...', '\n')
        
        while True:
            # get the client object and address
            client, address = self.sock.accept()
            # simple protocol for LiDAR
            rd = client.recv(128)
            cn =rd.decode('utf-8')
            if (cn=='LiDAR'):   # the client is ok
                nc =self.getNoClients()
                nc=nc+1
                id = 100+nc
                dpacked = pack('i', id)
        
                client.send(dpacked)
                
                # add client to list
                self.clients.append(client)
                # set a timeout on the connection
                client.settimeout(self.timeout)
                lidar = LiDAR(id)
                print('Create new LiDAR object  ID' , nc, client)
                self.lidars_list.append(lidar)
                self.clients_lidars_map[client] = lidar
                if (self.on_config_change_callback):
                    self.on_config_change_callback()
                if self.debug:
                    print(datetime.now(), 'CLIENT Connected', client, '\n')
                #self.on_connected_callback(client, address)
            else:
                client.close()
                print("client connection closed ... No LiDAR Client ???")

            # start a thread to listen to the client
            Thread(
                target=self.listen_to_client,
                args=(client, address,  self.on_receive_callback, self.on_disconnected_callback)
            ).start()

    def listen_to_client(self, client, address,  on_receive_callback, on_disconnected_callback):
        size = 1024
        while True:
            try:
                d = client.recv(size)
                if d:
                    lidar = self.clients_lidars_map[client]
                    iup = struct.iter_unpack("ifff", d)
                    for value in iup:
                      print('VALUE=', value)
                      cmd = value[0]
                      if ( cmd ==101):
                        #lidar.add_calibration (value[1], value[0] *3.14159/180)
                        lidar.add_2D(value[3], value[1] *3.14159/180) 
                        #if (self.on_new_data_callback):
                        self.on_new_data_callback(lidar, 1)
                      if ( cmd ==102):
                        #lidar.add_calibration (value[1], value[0] *3.14159/180)
                        i1 =lidar.add_3d(value[3], value[2] *3.14159/180, value[1]*3.14159/180) 
                        if (i1 ==1):
                            self.on_new_data_callback(lidar, 2)
                    #on_receive_callback(client, address, d)
                   
                else:
                    raise ValueError('CLIENT Disconnected')
    
            except Exception as e:
                if self.debug:
                    print(datetime.now(), e, client, '\n')

                print('REMOVE CLIENT and clean \n')

               
                client_index = self.clients.index(client)
                
               
                lid1 =self.clients_lidars_map[client]
                lidar_index=self.lidars_list.index(lid1)
                self.lidars_list.pop(lidar_index)
                del self.clients_lidars_map[client]
                self.clients.pop(client_index)
                client.close()
                # inform the main ->GUI
                if (self.on_config_change_callback):
                    self.on_config_change_callback()

                if on_disconnected_callback:
                    try:
                        on_disconnected_callback(client, address)
                    except Exception as e:
                        print('on_close_callback failed\n', e, '\n')
                return False
    
    def send_all(self, cmd):
        for client in self.clients:
            # send each client a message
            client.send(cmd)

    
    def on_connected_callback(self,client, address):
        
        return

    def on_receive_callback(self,client, address, data):
         #print('data received', client, address, data)
         # send a response back to the client
         #print ('ON RECEIVE CALLBACK')
         # res = data
         #response = dumps(res, default=str)
         # add new line chr for TD
         # response += '\n'
         #print(response)
         #client.send(response.encode('utf-8'))
         return
    def sim_new_lidar(self) :
        print('in TCP simulate new lidar')
        i1=len(self.lidars_list) 
        i2=i1+1 +100
        lidar= LiDAR(i2)
        self.lidars_list.append(lidar)
        if (self.on_config_change_callback):
                    self.on_config_change_callback()
        #gui.updateRadarStatus(serv.lidars_list)


def example_on_disconnected_callback(client, address):
    #print('client disconnected', client, address)
    return




if __name__ == "__main__":
    TCPServer(
        '192.168.1.159',
        8008,
        timeout=86400,
        on_disconnected_callback=example_on_disconnected_callback,
        debug=True,
    ).start()