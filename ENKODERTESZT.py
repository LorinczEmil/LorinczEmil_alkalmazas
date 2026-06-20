
import lgpio
import time
import cv2
import numpy as np
import threading
import socket
from flask import Flask, Response, jsonify
from luma.core.interface.serial import i2c
from luma.oled.device import ssd1306
from luma.core.render import canvas
 
app = Flask(__name__)
 
#  GPIO KIOSZTAS 
LEFT_IN1  = 16
LEFT_IN2  = 20
RIGHT_IN1 = 26
RIGHT_IN2 = 21
STBY      = 4
LEFT_PWM  = 12
RIGHT_PWM = 13
 
BAL_TRIG   = 18
BAL_ECHO   = 22
KOZEP_TRIG = 23
KOZEP_ECHO = 24
JOBB_TRIG  = 17
JOBB_ECHO  = 27
 
KRITIKUS = 20
TELJES   = 55
FORDULAS = 45
PWM_FREQ = 1000
 
#  PID SEBESSEGKORREKCIO 
# Ha a robot jobbra huz: novelj BAL_ALAP-ot
# Ha a robot balra huz: novelj JOBB_ALAP-ot
BAL_ALAP  = 55
JOBB_ALAP = 55
KP = 0.5
KI = 0.1
KD = 0.05
 
pid_hiba_elozo  = 0.0
pid_hiba_osszes = 0.0
pid_ido_elozo   = time.time()
 
def pid_reset():
    global pid_hiba_elozo, pid_hiba_osszes, pid_ido_elozo
    pid_hiba_elozo  = 0.0
    pid_hiba_osszes = 0.0
    pid_ido_elozo   = time.time()
 
def pid_szamit(bal_tavolsag, jobb_tavolsag):
    global pid_hiba_elozo, pid_hiba_osszes, pid_ido_elozo
 
    if bal_tavolsag == 999 and jobb_tavolsag == 999:
        return int(BAL_ALAP), int(JOBB_ALAP)
    if bal_tavolsag == 999:
        bal_tavolsag = jobb_tavolsag
    if jobb_tavolsag == 999:
        jobb_tavolsag = bal_tavolsag
 
    most = time.time()
    dt = most - pid_ido_elozo
    if dt <= 0:
        dt = 0.05
    pid_ido_elozo = most
 
    hiba = bal_tavolsag - jobb_tavolsag
    pid_hiba_osszes += hiba * dt
    hiba_valtozas = (hiba - pid_hiba_elozo) / dt
    pid_hiba_elozo = hiba
 
    korrekcio = KP * hiba + KI * pid_hiba_osszes + KD * hiba_valtozas
    bal_pwm  = max(20, min(100, BAL_ALAP  - korrekcio))
    jobb_pwm = max(20, min(100, JOBB_ALAP + korrekcio))
    return int(bal_pwm), int(jobb_pwm)
 
# --- MOD ---
# 0 = autonomos, 1 = szin kovetes, 2 = manualis
aktiv_mod      = 0
koveto_szin    = "kek"
statusz_szoveg = "Varakozas..."
 
# SZIN TARTOMANYOK HSV-BEN 
# HSV: Hue 0-179, Saturation 0-255, Value 0-255
SZINEK = {
    "kek": {
        "also": np.array([100, 100, 50]),
        "felso": np.array([130, 255, 255])
    },
    "piros": {
        "also":  np.array([0,   120, 70]),
        "felso": np.array([10,  255, 255]),
        "also2": np.array([170, 120, 70]),
        "felso2":np.array([180, 255, 255])
    },
    "zold": {
        "also": np.array([40, 80, 50]),
        "felso": np.array([80, 255, 255])
    },
    "sarga": {
        "also": np.array([20, 100, 100]),
        "felso": np.array([35, 255, 255])
    },
    "narancs": {
        "also": np.array([10, 100, 100]),
        "felso": np.array([20, 255, 255])
    }
}
 
# --- GPIO INIT ---
h = lgpio.gpiochip_open(0)
 
for pin in [LEFT_IN1, LEFT_IN2, RIGHT_IN1, RIGHT_IN2,
            STBY, LEFT_PWM, RIGHT_PWM,
            BAL_TRIG, KOZEP_TRIG, JOBB_TRIG]:
    lgpio.gpio_claim_output(h, pin, 0)
 
for pin in [BAL_ECHO, KOZEP_ECHO, JOBB_ECHO]:
    lgpio.gpio_claim_input(h, pin)
 
lgpio.gpio_write(h, STBY, 1)
lgpio.tx_pwm(h, LEFT_PWM,  PWM_FREQ, 0)
lgpio.tx_pwm(h, RIGHT_PWM, PWM_FREQ, 0)
 
#  OLED 
oled = None
def oled_init():
    global oled
    try:
        serial = i2c(port=1, address=0x3C)
        oled = ssd1306(serial, width=128, height=32)
        print("OLED kesz.")
    except Exception as e:
        print("OLED hiba: " + str(e))
 
def get_ip():
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except:
        return "N/A"
 
def oled_frissit(sor1, sor2, sor3):
    if oled is None:
        return
    try:
        with canvas(oled) as draw:
            draw.text((0,  0), sor1[:20], fill="white")
            draw.text((0, 11), sor2[:20], fill="white")
            draw.text((0, 22), sor3[:20], fill="white")
    except:
        pass
 
def oled_thread():
    while True:
        if aktiv_mod == 1:
            oled_frissit("SZIN KOVETES",
                         koveto_szin.upper(),
                         statusz_szoveg[:20])
        elif aktiv_mod == 0:
            oled_frissit("AUTONOMOS MOD",
                         get_ip(),
                         statusz_szoveg[:20])
        else:
            oled_frissit("MANUALIS MOD",
                         get_ip(),
                         statusz_szoveg[:20])
        time.sleep(1)
 
#  KAMERA 
camera = cv2.VideoCapture(0)
camera.set(cv2.CAP_PROP_FRAME_WIDTH,  320)
camera.set(cv2.CAP_PROP_FRAME_HEIGHT, 240)
camera.set(cv2.CAP_PROP_FPS, 20)
 
latest_frame = None
frame_lock   = threading.Lock()
 
def capture_thread():
    global latest_frame
    while True:
        ret, frame = camera.read()
        if ret:
            with frame_lock:
                latest_frame = frame.copy()
        time.sleep(0.05)
 
def get_szin_maszk(frame_hsv, szin_nev):
    if szin_nev not in SZINEK:
        return None
    s = SZINEK[szin_nev]
    maszk = cv2.inRange(frame_hsv, s["also"], s["felso"])
    # Pirosnal ket tartomany
    if "also2" in s:
        maszk2 = cv2.inRange(frame_hsv, s["also2"], s["felso2"])
        maszk = cv2.bitwise_or(maszk, maszk2)
    # Zaj szures
    kernel = np.ones((5, 5), np.uint8)
    maszk = cv2.morphologyEx(maszk, cv2.MORPH_OPEN,  kernel)
    maszk = cv2.morphologyEx(maszk, cv2.MORPH_CLOSE, kernel)
    return maszk
 
def gen_frames():
    while True:
        with frame_lock:
            if latest_frame is None:
                time.sleep(0.05)
                continue
            frame = latest_frame.copy()
 
        # Ha szin kovetes modban van, rajzoljuk ra a detektalt foltot
        if aktiv_mod == 1:
            hsv   = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
            maszk = get_szin_maszk(hsv, koveto_szin)
            if maszk is not None:
                contours, _ = cv2.findContours(
                    maszk, cv2.RETR_EXTERNAL,
                    cv2.CHAIN_APPROX_SIMPLE)
                if contours:
                    c = max(contours, key=cv2.contourArea)
                    area = cv2.contourArea(c)
                    if area > 500:
                        x, y, w, hh = cv2.boundingRect(c)
                        cx = x + w // 2
                        cy = y + hh // 2
                        cv2.rectangle(frame, (x, y),
                                      (x+w, y+hh), (0, 255, 0), 2)
                        cv2.circle(frame, (cx, cy), 5,
                                   (0, 0, 255), -1)
                        cv2.putText(frame,
                                    koveto_szin + " " + str(int(area)),
                                    (x, y - 5),
                                    cv2.FONT_HERSHEY_SIMPLEX,
                                    0.5, (0, 255, 0), 1)
 
        ret, buffer = cv2.imencode('.jpg', frame,
                       [cv2.IMWRITE_JPEG_QUALITY, 70])
        if not ret:
            continue
        yield (b'--frame\r\n'
               b'Content-Type: image/jpeg\r\n\r\n'
               + buffer.tobytes() + b'\r\n')
 
# --- MOTOR PARANCSOK ---
def set_pwm(pin, duty):
    duty = max(0, min(100, int(duty)))
    lgpio.tx_pwm(h, pin, PWM_FREQ, duty)
 
def elore(bal=TELJES, jobb=TELJES):
    lgpio.gpio_write(h, LEFT_IN1,  1)
    lgpio.gpio_write(h, LEFT_IN2,  0)
    lgpio.gpio_write(h, RIGHT_IN1, 1)
    lgpio.gpio_write(h, RIGHT_IN2, 0)
    set_pwm(LEFT_PWM,  bal)
    set_pwm(RIGHT_PWM, jobb)
 
def hatra(seb=FORDULAS):
    lgpio.gpio_write(h, LEFT_IN1,  0)
    lgpio.gpio_write(h, LEFT_IN2,  1)
    lgpio.gpio_write(h, RIGHT_IN1, 0)
    lgpio.gpio_write(h, RIGHT_IN2, 1)
    set_pwm(LEFT_PWM,  seb)
    set_pwm(RIGHT_PWM, seb)
 
def bal_fordulat(seb=FORDULAS):
    lgpio.gpio_write(h, LEFT_IN1,  0)
    lgpio.gpio_write(h, LEFT_IN2,  1)
    lgpio.gpio_write(h, RIGHT_IN1, 1)
    lgpio.gpio_write(h, RIGHT_IN2, 0)
    set_pwm(LEFT_PWM,  seb)
    set_pwm(RIGHT_PWM, seb)
 
def jobb_fordulat(seb=FORDULAS):
    lgpio.gpio_write(h, LEFT_IN1,  1)
    lgpio.gpio_write(h, LEFT_IN2,  0)
    lgpio.gpio_write(h, RIGHT_IN1, 0)
    lgpio.gpio_write(h, RIGHT_IN2, 1)
    set_pwm(LEFT_PWM,  seb)
    set_pwm(RIGHT_PWM, seb)
 
def stop():
    set_pwm(LEFT_PWM,  0)
    set_pwm(RIGHT_PWM, 0)
    lgpio.gpio_write(h, LEFT_IN1,  0)
    lgpio.gpio_write(h, LEFT_IN2,  0)
    lgpio.gpio_write(h, RIGHT_IN1, 0)
    lgpio.gpio_write(h, RIGHT_IN2, 0)
 
#  TAVOLSAGMERES 
def mer_egyszer(trig, echo):
    lgpio.gpio_write(h, trig, 1)
    time.sleep(0.00001)
    lgpio.gpio_write(h, trig, 0)
    limit = time.time() + 0.05
    start = time.time()
    while lgpio.gpio_read(h, echo) == 0:
        start = time.time()
        if start > limit:
            return None
    end = time.time()
    while lgpio.gpio_read(h, echo) == 1:
        end = time.time()
        if end > limit:
            return None
    cm = (end - start) * 17150
    if 2 <= cm <= 400:
        return round(cm, 1)
    return None
 
def mer_kozep():
    eredmenyek = []
    for _ in range(3):
        v = mer_egyszer(KOZEP_TRIG, KOZEP_ECHO)
        if v is not None:
            eredmenyek.append(v)
        time.sleep(0.01)
    if not eredmenyek:
        return 999
    eredmenyek.sort()
    return eredmenyek[len(eredmenyek) // 2]
 
#  SZIN KOVETO LOGIKA 
def szin_kovetes_ciklus():
    global statusz_szoveg
 
    # Kep szelessege - alap erteke addig amig kamera nem indul
    kep_szelesseg = 320
    # Kozep zona hatara: bal/jobb tartomany
    KOZEP_TOL  = kep_szelesseg // 4  # 80px
    # Min folt meret pixelben
    MIN_TERULET = 800
    # Celterulet - ha elerte, megall
    CEL_TERULET = 25000
 
    while True:
        if aktiv_mod != 1:
            time.sleep(0.1)
            continue
 
        # Akadaly ellenorzes
        tavolsag = mer_kozep()
        if tavolsag < KRITIKUS:
            stop()
            statusz_szoveg = "Akadaly! Stop."
            time.sleep(0.3)
            continue
 
        # Kep lekeres
        with frame_lock:
            if latest_frame is None:
                time.sleep(0.05)
                continue
            frame = latest_frame.copy()
 
        kep_szelesseg = frame.shape[1]
        kep_magassag  = frame.shape[0]
        kozep_x = kep_szelesseg // 2
 
        # Szin maszk
        hsv   = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        maszk = get_szin_maszk(hsv, koveto_szin)
 
        if maszk is None:
            stop()
            statusz_szoveg = "Ismeretlen szin."
            time.sleep(0.1)
            continue
 
        # KontUrok keresEse
        contours, _ = cv2.findContours(
            maszk, cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE)
 
        if not contours:
            # Nincs szin - forgat es keres
            statusz_szoveg = "Keres..."
            jobb_fordulat(30)
            time.sleep(0.1)
            stop()
            time.sleep(0.05)
            continue
 
        # Legnagyobb folt
        c    = max(contours, key=cv2.contourArea)
        area = cv2.contourArea(c)
 
        if area < MIN_TERULET:
            statusz_szoveg = "Tul kicsi folt."
            jobb_fordulat(30)
            time.sleep(0.1)
            stop()
            time.sleep(0.05)
            continue
 
        # Folt kozeppontja
        M  = cv2.moments(c)
        if M["m00"] == 0:
            continue
        cx = int(M["m10"] / M["m00"])
 
        # Elerte-e a celteruletet?
        if area > CEL_TERULET:
            stop()
            statusz_szoveg = "Celt ert!"
            time.sleep(0.5)
            continue
 
        # Irany szamitas
        elteres = cx - kozep_x
 
        if abs(elteres) < KOZEP_TOL:
            # Kozepen van - elore
            gyorsulas = min(TELJES, 35 + int(area / 1000))
            elore(gyorsulas, gyorsulas)
            statusz_szoveg = "Koveti: " + koveto_szin
        elif elteres < 0:
            # Bal oldalon - balra fordulat
            ertek = abs(elteres) / (kep_szelesseg // 2)
            bal_pwm  = int(TELJES * (1 - ertek * 0.7))
            jobb_pwm = TELJES
            elore(bal_pwm, jobb_pwm)
            statusz_szoveg = "Balra igazit."
        else:
            # Jobb oldalon - jobbra fordulat
            ertek = elteres / (kep_szelesseg // 2)
            bal_pwm  = TELJES
            jobb_pwm = int(TELJES * (1 - ertek * 0.7))
            elore(bal_pwm, jobb_pwm)
            statusz_szoveg = "Jobbra igazit."
 
        time.sleep(0.05)
 
#  AUTONOMOS LOGIKA 
def autonomos_ciklus():
    global statusz_szoveg
 
    FIGYELEM = 30
 
    while True:
        if aktiv_mod != 0:
            time.sleep(0.1)
            continue
 
        bal   = mer_egyszer(BAL_TRIG,   BAL_ECHO)   or 999
        time.sleep(0.01)
        kozep = mer_egyszer(KOZEP_TRIG, KOZEP_ECHO) or 999
        time.sleep(0.01)
        jobb  = mer_egyszer(JOBB_TRIG,  JOBB_ECHO)  or 999
 
        if kozep < KRITIKUS:
            statusz_szoveg = "Kritikus!"
            pid_reset()
            stop()
            time.sleep(0.2)
            hatra()
            time.sleep(0.4)
            stop()
            time.sleep(0.1)
            if bal > jobb:
                bal_fordulat()
            else:
                jobb_fordulat()
            time.sleep(0.4)
            stop()
        elif kozep < FIGYELEM:
            statusz_szoveg = "Figyelem."
            pid_reset()
            if bal > jobb:
                bal_fordulat()
            else:
                jobb_fordulat()
            time.sleep(0.25)
            stop()
        elif bal < FIGYELEM:
            statusz_szoveg = "Bal akadaly."
            pid_reset()
            jobb_fordulat()
            time.sleep(0.15)
            stop()
        elif jobb < FIGYELEM:
            statusz_szoveg = "Jobb akadaly."
            pid_reset()
            bal_fordulat()
            time.sleep(0.15)
            stop()
        else:
            bal_pwm, jobb_pwm = pid_szamit(bal, jobb)
            statusz_szoveg = "Elore. B:" + str(bal_pwm) + " J:" + str(jobb_pwm)
            elore(bal_pwm, jobb_pwm)
 
        time.sleep(0.05)
 
#  FLASK VEGPONTOK 
@app.route('/ping')
def ping():
    return 'OK', 200
 
@app.route('/video_feed')
def video_feed():
    return Response(gen_frames(),
                    mimetype='multipart/x-mixed-replace; boundary=frame')
 
@app.route('/')
def index():
    return """
    <html>
      <body style="margin:0; background:black;">
        <img src="/video_feed" style="width:100%;">
      </body>
    </html>
    """
 
@app.route('/status')
def status():
    return statusz_szoveg, 200
 
@app.route('/sensors')
def sensors():
    bal   = mer_egyszer(BAL_TRIG,   BAL_ECHO)   or 999
    kozep = mer_egyszer(KOZEP_TRIG, KOZEP_ECHO) or 999
    jobb  = mer_egyszer(JOBB_TRIG,  JOBB_ECHO)  or 999
    return jsonify({'bal': bal, 'kozep': kozep, 'jobb': jobb})
 
@app.route('/szinek')
def szinek():
    return jsonify({'elerheto': list(SZINEK.keys()),
                    'aktiv': koveto_szin})
 
@app.route('/command/<cmd>')
def command(cmd):
    global aktiv_mod, koveto_szin, statusz_szoveg
    print("Parancs: " + cmd)
 
    if cmd == 'AUTO_START':
        aktiv_mod = 0
        statusz_szoveg = "Autonomos mod."
    elif cmd == 'COLOR_START':
        aktiv_mod = 1
        statusz_szoveg = "Szin kovetes: " + koveto_szin
    elif cmd.startswith('COLOR_SET_'):
        szin = cmd.replace('COLOR_SET_', '').lower()
        if szin in SZINEK:
            koveto_szin = szin
            statusz_szoveg = "Szin: " + koveto_szin
    elif cmd == 'AUTO_STOP' or cmd == 'STOP':
        aktiv_mod = 2
        stop()
        statusz_szoveg = "Leallitva."
    elif cmd == 'FORWARD':
        aktiv_mod = 2
        elore()
    elif cmd == 'BACKWARD':
        aktiv_mod = 2
        hatra()
    elif cmd == 'LEFT':
        aktiv_mod = 2
        bal_fordulat()
    elif cmd == 'RIGHT':
        aktiv_mod = 2
        jobb_fordulat()
 
    return 'OK', 200
 
#  MAIN 
def main():
    try:
        oled_init()
        oled_frissit("RC AUTO", "Indul...", get_ip())
 
        # Capture szAl
        ct = threading.Thread(target=capture_thread)
        ct.daemon = True
        ct.start()
 
        # AutonOmos szAl
        at = threading.Thread(target=autonomos_ciklus)
        at.daemon = True
        at.start()
 
        # SzIn kOvetO szAl
        st = threading.Thread(target=szin_kovetes_ciklus)
        st.daemon = True
        st.start()
 
        # OLED szAl
        ot = threading.Thread(target=oled_thread)
        ot.daemon = True
        ot.start()
 
        ip = get_ip()
        print("Szerver: http://" + ip + ":8000")
        print("Szinek: /command/COLOR_SET_kek")
        print("        /command/COLOR_SET_piros")
        print("        /command/COLOR_SET_zold")
        print("        /command/COLOR_SET_sarga")
        print("Inditas: /command/COLOR_START")
 
        app.run(host='0.0.0.0', port=8000,
                threaded=True, debug=False)
 
    except KeyboardInterrupt:
        print("Megszakitva.")
    finally:
        stop()
        lgpio.gpio_write(h, STBY, 0)
        lgpio.gpiochip_close(h)
        camera.release()
        if oled:
            oled.cleanup()
        print("GPIO cleanup kesz.")
 
if __name__ == '__main__':
    main()
