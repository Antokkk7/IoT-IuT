"""TP2 etape 2.3 : recevoir les images du CoreS3 par MQTT et les afficher.

Installation :
    pip install paho-mqtt pillow
    (sous Windows : py -m pip install paho-mqtt pillow)

Lancement :
    python afficher_image.py
"""

import io
from datetime import datetime

import paho.mqtt.client as mqtt
from PIL import Image

# Configuration
INITIALES = "AP"  # <-- A REMPLACER par vos initiales
mqttServer = "mqtt.iut-blagnac.fr"
mqttPort = 8883

topic_image = f"sandbox/student/iut/info/iot/{INITIALES}/CoreS3/camera/image"
topic_alert = f"sandbox/student/iut/info/iot/{INITIALES}/CoreS3/imu/alert"


# Appelee a chaque (re)connexion : on s'abonne ici pour se reabonner
# automatiquement si la connexion tombe.
def on_connect(mqttc, obj, flags, reason_code, properties):
    print("Connecte au broker :", reason_code)
    # QoS 0 : au plus une fois (pas d'accuse de reception)
    mqttc.subscribe(topic_image, qos=0)
    mqttc.subscribe(topic_alert, qos=0)
    print("En attente d'images sur", topic_image)


# Callback de reception des messages
def get_data(mqttc, obj, msg):
    if msg.topic == topic_alert:
        print("ALERTE recue :", msg.payload.decode("utf-8", errors="replace"))
        return

    print(f"Image recue : {len(msg.payload)} octets")
    try:
        img = Image.open(io.BytesIO(msg.payload))
        img.load()
    except Exception as e:
        print("Message recu mais ce n'est pas une image JPEG valide :", e)
        return

    nom = datetime.now().strftime("image_%Y%m%d_%H%M%S.jpg")
    img.save(nom)
    print("Image enregistree :", nom)
    img.show()  # ouvre la visionneuse d'images du systeme


# Connexion et souscription
mqttc = mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION2)

# les callbacks (a definir AVANT la connexion)
mqttc.on_connect = on_connect
mqttc.on_message = get_data

# TLS : on utilise la liste d'autorites de certifi (contient HARICA)
import certifi
mqttc.tls_set(ca_certs=certifi.where())
mqttc.username_pw_set("student", "student")

# Connexion au broker
mqttc.connect(mqttServer, port=mqttPort, keepalive=60)
mqttc.loop_forever()
