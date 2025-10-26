##########################################
# William Legrand  & Vlad Dragan
# Gymnase de Nyon
# TM-Informatique Embarquée - 2025
##########################################

# Functions used by the WEB Server
#

from math import cos, sin
import socket
from time import sleep
DEBUG = 0


def init(myIDs, li, os, pow, cbf):
    global lidar
    lidar = li
    global o_serv
    o_serv = os
    global callback_update
    callback_update = cbf

    isWorking = False
    global myID
    myID = myIDs
    global power
    power = pow

    global DW
    DW = 400

    global RMAX
    RMAX = 100


def client_handler(srv):
    cs, ca = srv.accept()
    print('Serving:', ca)
    cs.setsockopt(socket.SOL_SOCKET, 20, req_handler)


def set_id(newid):
    global myID
    myID = newid


def req_handler(cs):

    #print(" Start request handler ")
    callback_update("Process request", 0)
    try:
        request = cs.recv(1024)
        request = str(request)
        #print('Request content = %s' % request)

        try:
            request = request.split()[1]
            #print('Request:', request)
        except IndexError:
            print('Index ERRROR')
            pass

        # Process the request and update variables
        svgtxt = ''

        if request == '/scanon?':
            callback_update("Start Scan", 0)
            txt = simple_scan()
            svgtxt = svgplot()
            svgtxt = svgtxt.replace("$DATA$", txt)
            svgtxt = svgtxt.replace("$RMAX$", str(RMAX))
            rep = webpage() + '\n'+svgtxt + ' <br>  <a href="/"> Back</a></html>'
            cs.write(rep)
            o_serv.step_until_angle(0)
            callback_update("Waiting for CMDs", 0)

        elif request == '/':  # for home page
            callback_update("Serv HP", 0)
            tx2 = webpage()
            cs.write(tx2)
            callback_update("Waiting for CMDs", 0)

        else:

            tx1 = " "
            cs.write(tx1)

     #  else:
     #     print('Client close connection')
    except Exception as e:
        print('Request Handler Error:', e)
    cs.close()
    print('Client close connection')


def simple_scan():
    global RMAX
    Np = 90
    deltaP = 360/Np
    x = []
    y = []
    r = []
    txt = ''
    o_serv.step_until_angle(0)
    o_serv.step_degrees(-180)
    for i in range(0, Np):
        sleep(0.1)

        dis = lidar.getData()
        ph1 = i*deltaP - 180
        ph = ph1*3.14159/180
        xp = cos(ph)*dis
        yp = sin(ph)*dis
        if (DEBUG == 1):
            print("i =%3d,ph = %5d,xp = %5d, yp=%5d, D=%5d" %
                  (i, ph1, xp, yp, dis))

        x.append(xp)
        y.append(yp)
        r.append(dis)
        o_serv.step_degrees(deltaP)

    # o_serv.step_until_angle ( 0)
    rmax1 = max(r)
    rmax2 = rmax1/10
    rmax3 = round(rmax2)
    RMAX = (rmax3+1)*10

    facX = DW/(2*RMAX)
    facY = DW/(2*RMAX)

    for i in range(0, Np):
        x1 = (x[i]+RMAX)*facX
        y1 = DW-(y[i] + RMAX)*facY
        txt = txt + str(x1) + ',' + str(y1) + '\n'

    # set last point == first for 360 scan
    #
    x1e = (x[0]+RMAX)*facX
    y1e = DW-(y[0] + RMAX)*facY
    txt = txt + str(x1e) + ',' + str(y1e) + '\n'
    return txt


def webpage():
    html = f"""
        <!DOCTYPE html>
        <html>
        <head>
            <title>Pico LiDAR Server</title>
            <meta name="viewport" content="width=device-width, initial-scale=1">
            <link rel="icon" href="data:,">
        </head>
        <body>
            <h2> LIDAR $ID$ </h2>
            <h3> Battery $RB$ </h3>
            <h2>SCAN  Control</h2>
            <form action="./scanon">
                <input type="submit" value="SCAN" />
            </form>
            <br>
        </body>
        
        """
    ax = str(html)
    tbp = power.read_battery_str()
    ax = ax.replace("$RB$", tbp)
    ax = ax.replace("$ID$", str(myID))

    return str(ax)


def svgplot():
    html = f"""
        <svg width="400" height="400" viewBox="0 0 400 400" class="chart">
        <circle r="50%" cx="50%" cy="50%" fill="#66ff33" stroke="blue" stroke-width="2" opacity="0.2" />
        <circle r="40%" cx="50%" cy="50%" fill="none" stroke="blue" stroke-width="1" opacity="0.4" />
        <circle r="30%" cx="50%" cy="50%" fill="none" stroke="blue" stroke-width="1" opacity="0.4" />
        <circle r="20%" cx="50%" cy="50%" fill="none" stroke="blue" stroke-width="1" opacity="0.4" />
        <circle r="10%" cx="50%" cy="50%" fill="none" stroke="blue" stroke-width="1" opacity="0.4" />
        <circle r="2" cx="50%" cy="50%" fill="none" stroke="blue" stroke-width="1" opacity="0.4" />

        <line x1="0" y1="50%" x2="100%" y2="50%" style="stroke:black;stroke-width:1" opacity="0.4"/>
        <line x1="50%" y1="0" x2="50%" y2="100%" style="stroke:black;stroke-width:1" opacity="0.4"/>
        <line x1="14.64%" y1="14.64%" x2="85.35%" y2="85.35%" style="stroke:black;stroke-width:1" opacity="0.4"/>
        <line x1="14.64%" y1="85.35%" x2="85.35%" y2="14.64%" style="stroke:black;stroke-width:1" opacity="0.4"/>
        <text x="92%" y="54%" fill="red" stroke="red" font-size="12">$RMAX$ </text>
        <polyline
            fill="none"
            stroke="#0074d9"
            stroke-width="3"
            points="$DATA$"
        />
        </svg>
        """
    return str(html)
