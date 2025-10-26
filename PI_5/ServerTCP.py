##########################################
# William Legrand  & Vlad Dragan
# Gymnase de Nyon
# TM-Informatique Embarquée - 2025
##########################################
# The multi-threaded TCP Server  -> communicates with LiDAR systems
#  Sends scan commands and receives the data
#
from datetime import datetime
from json import loads, dumps
from LiDAR import LiDAR
import socket
import struct
from threading import Thread
from struct import pack, unpack


class TCPServer(Thread):
    def __init__(self, host, port, timeout=60, on_config_change_callback=None, on_new_data_callback=None):
        self.host = host
        self.port = port
        self.timeout = timeout

        # function used to notify on change in configuration
        self.on_config_change_callback = on_config_change_callback
        # function used to notify on new data used for graphical representation
        self.on_new_data_callback = on_new_data_callback

        self.clients = []     # array for TCP connections
        self.lidars_list = []  # array of LiDAR objects
        self.clients_lidars_map = {}  # maps TCP clients to LiDAR objects
        Thread.__init__(self)

    # run the Thread
    def run(self):
        print(datetime.now(), 'Starting TCP Server ..', '\n')
        self.listen()

    def listen(self):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        # bind the socket to its host and port
        self.sock.bind((self.host, self.port))
        # start listening for a client
        self.sock.listen(5)
        while True:
            # get the client object and address
            client, address = self.sock.accept()
            # simple protocol for the LiDAR clients
            rd = client.recv(128)
            cn = rd.decode('utf-8')
            returnId = 0
            if (cn == "LiDAR1"):
                returnID = 101
            if (cn == "LiDAR2"):
                returnID = 102
            if (cn == "LiDAR"):
                nc = len(self.lidars_list)
                nc = nc+1
                returnID = 100+nc
            if (returnID > 0):   # the client is ok
                dpacked = pack('i', returnID)
                client.send(dpacked)
                # add client to list
                self.clients.append(client)
                # set a timeout on the connection
                client.settimeout(self.timeout)
                # create a new LiDAR object for this client
                lidar = LiDAR(returnID)
                print('Create new LiDAR object  ID', returnID, client)
                self.lidars_list.append(lidar)
                self.clients_lidars_map[client] = lidar
                if (self.on_config_change_callback):
                    self.on_config_change_callback()
            else:
                client.close()
                print("client connection closed ... ???")

            # start a thread to listen to the client
            Thread(
                target=self.listen_to_client, args=(client)).start()

    def listen_to_client(self, client):
        size = 1024
        while True:
            try:
                d = client.recv(size)
                if d:
                    lidar = self.clients_lidars_map[client]
                    iup = struct.iter_unpack("ifff", d)
                    for value in iup:
                        cmd = value[0]
                        if (cmd == 101):
                            i1 = lidar.add_2D(value[3], value[1])
                            if (i1 == 1):
                                self.on_new_data_callback(lidar, 1)
                        if (cmd == 102):
                            i1 = lidar.add_3d(value[3], value[2], value[1])
                            if (i1 == 1):
                                self.on_new_data_callback(lidar, 2)

                else:
                    raise ValueError('CLIENT Disconnected')

            except Exception as e:
                print('REMOVE CLIENT and clean', e, client, '\n')
                client_index = self.clients.index(client)
                lid1 = self.clients_lidars_map[client]
                lidar_index = self.lidars_list.index(lid1)
                self.lidars_list.pop(lidar_index)
                del self.clients_lidars_map[client]
                self.clients.pop(client_index)
                client.close()
                # inform the main  & the GUI
                if (self.on_config_change_callback):
                    self.on_config_change_callback()

                return False

    def send_all(self, cmd):
        # send cmd to all LiDARs
        for client in self.clients:
            client.send(cmd)
