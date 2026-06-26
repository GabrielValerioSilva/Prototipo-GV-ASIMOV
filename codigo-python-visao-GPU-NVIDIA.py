import cv2
import time
import math
import random
from collections import deque

import numpy as np
import serial

import torch
import torch.nn as nn
import torch.optim as optim

import mediapipe as mp
from ultralytics import YOLO


# ==========================================================
# CONFIGURAÇÕES GERAIS
# ==========================================================

PORTA_ESP32 = "COM10"
BAUD = 115200
CAMERA_ID = 0

# 25 Hz de comando para o ESP32
INTERVALO_SERIAL_S = 0.04

# Ângulos
ANGULO_ABERTO = 0
ANGULO_FECHADO = 180

# Calibração inicial da mão
ABERTURA_REF_ABERTA = 2.05
ABERTURA_REF_FECHADA = 1.05

# Suavização
FILTRO_MEDICAO = 0.20
FILTRO_FINAL = 0.28

# Controle do servo
PASSO_MIN = 5
PASSO_MAX = 25
DIVISOR_VELOCIDADE = 12.0

# ==========================================================
# RTX 3060 / YOLO
# ==========================================================

# Modelo pesado para usar mais RTX.
# Se ficar lento demais, troque para yolov8m-worldv2.pt ou yolov8s-worldv2.pt
MODELO_YOLO = "yolov8x-worldv2.pt"

IMG_SIZE_YOLO = 1280

# 1 = usa GPU normal.
# 2 ou 3 = força mais carga na RTX, mas aumenta atraso.
REPETICOES_YOLO = 2

CONF_MIN_YOLO = 0.10

CLASSES_YOLO = [
    "open hand",
    "closed fist",
    "fist",
    "hand",
    "human hand",
    "palm",
]

# Peso da decisão do YOLO na fusão.
# 0.0 = usa só landmarks.
# 1.0 = usa só YOLO.
# Recomendado: 0.25 a 0.45.
PESO_YOLO_NA_FUSAO = 0.35

# ==========================================================
# REDE NEURAL DE PREDIÇÃO TEMPORAL
# ==========================================================

HISTORICO_REDE = 16
FEATURES = 8

BATCH_TREINO = 128
BUFFER_TREINO_MAX = 2500

# A rede começa a influenciar depois de alguns passos de treino.
PASSOS_TREINO_MINIMO = 80

PESO_REDE_NA_PREDICAO = 0.35

# Treina online a cada N frames
TREINAR_A_CADA_N_FRAMES = 2

# Predição no futuro:
# 0.04 a 0.10 ajuda a compensar atraso da câmera/servo.
PREDICAO_FUTURO_S = 0.08

# ==========================================================
# DEBUG
# ==========================================================

MOSTRAR_TX = True
MOSTRAR_RX = True

TESTAR_SERVO_AO_INICIAR = True

# ==========================================================
# FUNÇÕES BÁSICAS
# ==========================================================

def limitar(valor, minimo, maximo):
    return max(minimo, min(maximo, valor))


def distancia_lm(p1, p2):
    return math.sqrt(
        (p1.x - p2.x) ** 2 +
        (p1.y - p2.y) ** 2 +
        (p1.z - p2.z) ** 2
    )


def abrir_serial():
    print(f"Abrindo serial em {PORTA_ESP32}...")
    ser = serial.Serial(PORTA_ESP32, BAUD, timeout=0.02)
    time.sleep(2.0)
    print("Serial conectada.")
    return ser


def enviar_comando(ser, comando):
    ser.write((comando + "\n").encode("utf-8"))
    ser.flush()


def enviar_hand(ser, angulo, passo, confianca):
    comando = f"HAND,{int(angulo)},{int(passo)},{int(confianca)}"

    if MOSTRAR_TX:
        print("TX:", comando)

    enviar_comando(ser, comando)


def ler_serial(ser):
    try:
        while ser.in_waiting > 0:
            linha = ser.readline().decode("utf-8", errors="ignore").strip()
            if linha and MOSTRAR_RX:
                print("ESP32:", linha)
    except Exception:
        pass


def desenhar_texto(frame, texto, x, y, escala=0.62, cor=(0, 255, 255), espessura=2):
    cv2.putText(
        frame,
        texto,
        (x, y),
        cv2.FONT_HERSHEY_SIMPLEX,
        escala,
        cor,
        espessura
    )


# ==========================================================
# MEDIAPIPE LANDMARKS
# ==========================================================

def calcular_abertura_mao(hand_landmarks):
    lm = hand_landmarks.landmark

    punho = lm[0]
    base_indicador = lm[5]
    base_medio = lm[9]
    base_mindinho = lm[17]

    pontas = [
        lm[8],
        lm[12],
        lm[16],
        lm[20],
    ]

    largura_palma = distancia_lm(base_indicador, base_mindinho)
    comprimento_palma = distancia_lm(punho, base_medio)
    escala_palma = (largura_palma + comprimento_palma) / 2.0

    if escala_palma < 0.01:
        return ABERTURA_REF_ABERTA

    valores = []

    for ponta in pontas:
        valores.append(distancia_lm(ponta, punho) / escala_palma)

    return sum(valores) / len(valores)


def abertura_para_fechamento(abertura, ref_aberta, ref_fechada):
    if abs(ref_aberta - ref_fechada) < 0.05:
        return 0.0

    fechamento = (ref_aberta - abertura) / (ref_aberta - ref_fechada)
    return limitar(fechamento, 0.0, 1.0)


def fechamento_para_angulo(fechamento):
    angulo = ANGULO_ABERTO + fechamento * (ANGULO_FECHADO - ANGULO_ABERTO)
    return int(limitar(angulo, 0, 180))


# ==========================================================
# YOLO NA RTX
# ==========================================================

def carregar_yolo():
    if not torch.cuda.is_available():
        raise RuntimeError("CUDA não disponível. PyTorch não está vendo a RTX 3060.")

    print("CUDA disponível:", torch.cuda.is_available())
    print("GPU:", torch.cuda.get_device_name(0))
    print("Carregando YOLO na RTX:", MODELO_YOLO)

    torch.backends.cudnn.benchmark = True
    torch.set_float32_matmul_precision("high")

    model = YOLO(MODELO_YOLO)
    model.set_classes(CLASSES_YOLO)
    model.to("cuda:0")

    # Aquecimento
    dummy = np.zeros((IMG_SIZE_YOLO, IMG_SIZE_YOLO, 3), dtype=np.uint8)

    for _ in range(3):
        _ = model.predict(
            source=dummy,
            imgsz=IMG_SIZE_YOLO,
            conf=CONF_MIN_YOLO,
            device=0,
            half=True,
            verbose=False
        )

    torch.cuda.synchronize()

    print("YOLO pronto na RTX.")
    return model


def yolo_score_mao(model, frame):
    inicio = time.time()

    results = None

    for _ in range(REPETICOES_YOLO):
        results = model.predict(
            source=frame,
            imgsz=IMG_SIZE_YOLO,
            conf=CONF_MIN_YOLO,
            device=0,
            half=True,
            verbose=False
        )

    torch.cuda.synchronize()
    tempo_ms = (time.time() - inicio) * 1000.0

    open_score = 0.0
    closed_score = 0.0
    hand_score = 0.0
    deteccoes = []

    if results and len(results) > 0:
        r = results[0]

        if r.boxes is not None:
            for box in r.boxes:
                cls_id = int(box.cls[0])
                conf = float(box.conf[0])

                if cls_id < 0 or cls_id >= len(CLASSES_YOLO):
                    continue

                nome = CLASSES_YOLO[cls_id].lower()
                xyxy = box.xyxy[0].tolist()

                deteccoes.append((nome, conf, xyxy))

                if "open" in nome or "palm" in nome:
                    open_score = max(open_score, conf)

                if "fist" in nome or "closed" in nome:
                    closed_score = max(closed_score, conf)

                if "hand" in nome:
                    hand_score = max(hand_score, conf)

    soma = open_score + closed_score

    if soma > 0.05:
        fechamento_yolo = closed_score / soma
        confianca_yolo = limitar(soma, 0.0, 1.0)
    else:
        fechamento_yolo = 0.5
        confianca_yolo = 0.0

    memoria_mb = torch.cuda.memory_allocated(0) / 1024 / 1024

    return {
        "fechamento": fechamento_yolo,
        "confianca": confianca_yolo,
        "open_score": open_score,
        "closed_score": closed_score,
        "hand_score": hand_score,
        "deteccoes": deteccoes,
        "tempo_ms": tempo_ms,
        "memoria_mb": memoria_mb,
    }


def desenhar_yolo(frame, dados_yolo):
    for nome, conf, xyxy in dados_yolo["deteccoes"]:
        x1, y1, x2, y2 = map(int, xyxy)

        cv2.rectangle(
            frame,
            (x1, y1),
            (x2, y2),
            (255, 255, 0),
            2
        )

        cv2.putText(
            frame,
            f"RTX YOLO {nome} {conf:.2f}",
            (x1, max(25, y1 - 10)),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.55,
            (255, 255, 0),
            2
        )


# ==========================================================
# REDE NEURAL GRU DE PREDIÇÃO
# ==========================================================

class PreditorMovimentoGRU(nn.Module):
    def __init__(self, input_size=FEATURES, hidden_size=96, num_layers=2):
        super().__init__()

        self.gru = nn.GRU(
            input_size=input_size,
            hidden_size=hidden_size,
            num_layers=num_layers,
            batch_first=True,
            dropout=0.10
        )

        self.head = nn.Sequential(
            nn.Linear(hidden_size, 128),
            nn.ReLU(),
            nn.Linear(128, 64),
            nn.ReLU(),
            nn.Linear(64, 2),
            nn.Sigmoid()
        )

    def forward(self, x):
        y, _ = self.gru(x)
        ultimo = y[:, -1, :]
        return self.head(ultimo)


class TreinadorOnline:
    def __init__(self, device):
        self.device = device

        self.model = PreditorMovimentoGRU().to(device)
        self.optimizer = optim.AdamW(self.model.parameters(), lr=1e-3, weight_decay=1e-4)
        self.loss_fn = nn.MSELoss()

        self.buffer_features = deque(maxlen=BUFFER_TREINO_MAX)
        self.buffer_targets = deque(maxlen=BUFFER_TREINO_MAX)

        self.passos_treino = 0

    def adicionar(self, feature, target_angle_norm, target_speed_norm):
        self.buffer_features.append(np.array(feature, dtype=np.float32))
        self.buffer_targets.append(np.array([target_angle_norm, target_speed_norm], dtype=np.float32))

    def pode_predizer(self):
        return len(self.buffer_features) >= HISTORICO_REDE

    def pode_treinar(self):
        return len(self.buffer_features) >= HISTORICO_REDE + BATCH_TREINO + 2

    def predizer(self):
        if not self.pode_predizer():
            return None

        seq = list(self.buffer_features)[-HISTORICO_REDE:]
        x = torch.tensor(seq, dtype=torch.float32, device=self.device).unsqueeze(0)

        self.model.eval()

        with torch.no_grad():
            y = self.model(x)[0]

        angulo_norm = float(y[0].detach().cpu().item())
        velocidade_norm = float(y[1].detach().cpu().item())

        return angulo_norm, velocidade_norm

    def treinar_um_passo(self):
        if not self.pode_treinar():
            return None

        max_inicio = len(self.buffer_features) - HISTORICO_REDE - 1

        xs = []
        ys = []

        for _ in range(BATCH_TREINO):
            i = random.randint(0, max_inicio)

            seq = list(self.buffer_features)[i:i + HISTORICO_REDE]
            target = list(self.buffer_targets)[i + HISTORICO_REDE]

            xs.append(seq)
            ys.append(target)

        x = torch.tensor(np.array(xs), dtype=torch.float32, device=self.device)
        y = torch.tensor(np.array(ys), dtype=torch.float32, device=self.device)

        self.model.train()

        pred = self.model(x)
        loss = self.loss_fn(pred, y)

        self.optimizer.zero_grad()
        loss.backward()
        torch.nn.utils.clip_grad_norm_(self.model.parameters(), 1.0)
        self.optimizer.step()

        self.passos_treino += 1

        return float(loss.detach().cpu().item())


# ==========================================================
# CONTROLE / FUSÃO
# ==========================================================

def calcular_passo(angulo_atual, angulo_anterior, dt):
    dt = max(dt, 0.001)

    velocidade = abs(angulo_atual - angulo_anterior) / dt

    passo = int(velocidade / DIVISOR_VELOCIDADE)
    passo = int(limitar(passo, PASSO_MIN, PASSO_MAX))

    velocidade_norm = limitar(velocidade / 900.0, 0.0, 1.0)

    return passo, velocidade, velocidade_norm


def teste_inicial_servo(ser):
    print("Teste inicial do servo pelo ESP32...")

    enviar_comando(ser, "PING")
    time.sleep(0.4)
    ler_serial(ser)

    enviar_comando(ser, "TEST_OPEN")
    time.sleep(1.0)
    ler_serial(ser)

    enviar_comando(ser, "TEST_MID")
    time.sleep(1.0)
    ler_serial(ser)

    enviar_comando(ser, "TEST_CLOSE")
    time.sleep(1.0)
    ler_serial(ser)

    enviar_comando(ser, "TEST_OPEN")
    time.sleep(1.0)
    ler_serial(ser)


# ==========================================================
# MAIN
# ==========================================================

def main():
    global ABERTURA_REF_ABERTA
    global ABERTURA_REF_FECHADA

    if not torch.cuda.is_available():
        raise RuntimeError("PyTorch não achou CUDA. Instale torch com CUDA e confira driver NVIDIA.")

    device = torch.device("cuda:0")

    print("GPU detectada:", torch.cuda.get_device_name(0))

    ser = abrir_serial()

    if TESTAR_SERVO_AO_INICIAR:
        teste_inicial_servo(ser)

    yolo = carregar_yolo()

    treinador = TreinadorOnline(device=device)

    mp_hands = mp.solutions.hands
    mp_draw = mp.solutions.drawing_utils

    hands = mp_hands.Hands(
        static_image_mode=False,
        max_num_hands=1,
        model_complexity=1,
        min_detection_confidence=0.60,
        min_tracking_confidence=0.60
    )

    cap = cv2.VideoCapture(CAMERA_ID, cv2.CAP_DSHOW)

    if not cap.isOpened():
        cap = cv2.VideoCapture(CAMERA_ID)

    if not cap.isOpened():
        print("Erro: webcam não abriu.")
        enviar_comando(ser, "VIS_OFF")
        ser.close()
        return

    ultimo_tempo = time.time()
    ultimo_envio = 0.0
    ultimo_fps_tempo = time.time()
    ultimo_loss = None

    contador_frames = 0
    fps = 0.0

    fechamento_medido_filtrado = 0.0
    angulo_final_filtrado = 0.0
    angulo_anterior = 0.0

    ultima_abertura = ABERTURA_REF_ABERTA
    ultimo_fechamento_para_feature = 0.0
    ultimo_angulo_para_feature = 0.0
    ultimo_vel_norm = 0.0

    print()
    print("Rodando controle RTX.")
    print("Teclas na janela:")
    print("Q = sair")
    print("A = calibrar mão aberta")
    print("F = calibrar mão fechada")
    print()

    while True:
        ok, frame = cap.read()

        if not ok:
            print("Falha ao ler frame.")
            break

        agora = time.time()
        dt = agora - ultimo_tempo
        ultimo_tempo = agora

        frame = cv2.flip(frame, 1)

        # ==================================================
        # 1) YOLO na RTX
        # ==================================================

        dados_yolo = yolo_score_mao(yolo, frame)

        # ==================================================
        # 2) MediaPipe landmarks
        # ==================================================

        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        results = hands.process(rgb)

        hand_detectada = False
        fechamento_mp = None
        abertura = None

        if results.multi_hand_landmarks:
            hand_detectada = True

            hand_landmarks = results.multi_hand_landmarks[0]

            mp_draw.draw_landmarks(
                frame,
                hand_landmarks,
                mp_hands.HAND_CONNECTIONS
            )

            abertura = calcular_abertura_mao(hand_landmarks)
            ultima_abertura = abertura

            fechamento_mp = abertura_para_fechamento(
                abertura,
                ABERTURA_REF_ABERTA,
                ABERTURA_REF_FECHADA
            )

        # ==================================================
        # 3) Fusão YOLO + landmarks
        # ==================================================

        if fechamento_mp is None:
            fechamento_medido = dados_yolo["fechamento"]
            confianca = int(dados_yolo["confianca"] * 100)
        else:
            conf_yolo = dados_yolo["confianca"]

            peso_yolo = PESO_YOLO_NA_FUSAO * conf_yolo
            peso_mp = 1.0 - peso_yolo

            fechamento_medido = peso_mp * fechamento_mp + peso_yolo * dados_yolo["fechamento"]

            confianca = int(limitar(70 + 30 * conf_yolo, 0, 100))

        fechamento_medido_filtrado = (
            (1.0 - FILTRO_MEDICAO) * fechamento_medido_filtrado +
            FILTRO_MEDICAO * fechamento_medido
        )

        angulo_medido = fechamento_para_angulo(fechamento_medido_filtrado)

        passo_med, velocidade, velocidade_norm = calcular_passo(
            angulo_medido,
            angulo_anterior,
            dt
        )

        # ==================================================
        # 4) Rede neural GRU: treinamento online + predição
        # ==================================================

        feature = [
            fechamento_medido_filtrado,
            angulo_medido / 180.0,
            velocidade_norm,
            dados_yolo["fechamento"],
            dados_yolo["confianca"],
            dados_yolo["open_score"],
            dados_yolo["closed_score"],
            dados_yolo["hand_score"],
        ]

        target_angle_norm = angulo_medido / 180.0
        target_speed_norm = velocidade_norm

        treinador.adicionar(feature, target_angle_norm, target_speed_norm)

        if contador_frames % TREINAR_A_CADA_N_FRAMES == 0:
            loss = treinador.treinar_um_passo()
            if loss is not None:
                ultimo_loss = loss

        pred = treinador.predizer()

        if pred is not None and treinador.passos_treino >= PASSOS_TREINO_MINIMO:
            pred_angle_norm, pred_speed_norm = pred

            angulo_rede = int(limitar(pred_angle_norm * 180.0, 0, 180))

            # Predição física curta para compensar atraso.
            sinal = 1.0
            if angulo_medido < ultimo_angulo_para_feature:
                sinal = -1.0

            predicao_fisica = angulo_medido + sinal * velocidade * PREDICAO_FUTURO_S
            predicao_fisica = limitar(predicao_fisica, 0, 180)

            angulo_predito = (
                (1.0 - PESO_REDE_NA_PREDICAO) * predicao_fisica +
                PESO_REDE_NA_PREDICAO * angulo_rede
            )

        else:
            # Enquanto a rede ainda aprende, usa predição física simples.
            sinal = 1.0
            if angulo_medido < ultimo_angulo_para_feature:
                sinal = -1.0

            angulo_predito = angulo_medido + sinal * velocidade * PREDICAO_FUTURO_S
            angulo_predito = limitar(angulo_predito, 0, 180)

        angulo_final_filtrado = (
            (1.0 - FILTRO_FINAL) * angulo_final_filtrado +
            FILTRO_FINAL * angulo_predito
        )

        angulo_final = int(limitar(angulo_final_filtrado, 0, 180))

        passo_final, velocidade_final, _ = calcular_passo(
            angulo_final,
            angulo_anterior,
            dt
        )

        angulo_anterior = angulo_final

        ultimo_fechamento_para_feature = fechamento_medido_filtrado
        ultimo_angulo_para_feature = angulo_medido
        ultimo_vel_norm = velocidade_norm

        # ==================================================
        # 5) Envio ao ESP32
        # ==================================================

        if agora - ultimo_envio >= INTERVALO_SERIAL_S:
            enviar_hand(ser, angulo_final, passo_final, confianca)
            ultimo_envio = agora

        # ==================================================
        # 6) Métricas / desenho
        # ==================================================

        contador_frames += 1

        if agora - ultimo_fps_tempo >= 1.0:
            fps = contador_frames / (agora - ultimo_fps_tempo)
            contador_frames = 0
            ultimo_fps_tempo = agora

        desenhar_yolo(frame, dados_yolo)

        desenhar_texto(
            frame,
            f"RTX3060: {torch.cuda.get_device_name(0)}",
            20,
            30,
            cor=(0, 255, 0)
        )

        desenhar_texto(
            frame,
            f"YOLO CUDA: {dados_yolo['tempo_ms']:.1f} ms | VRAM: {dados_yolo['memoria_mb']:.0f} MB | FPS: {fps:.1f}",
            20,
            60,
            cor=(0, 255, 0)
        )

        desenhar_texto(
            frame,
            f"MP={fechamento_mp if fechamento_mp is not None else -1:.2f} | YOLO={dados_yolo['fechamento']:.2f} conf={dados_yolo['confianca']:.2f}",
            20,
            90
        )

        desenhar_texto(
            frame,
            f"ANGULO medido={angulo_medido} | final/predito={angulo_final} | passo={passo_final} | conf={confianca}",
            20,
            120
        )

        desenhar_texto(
            frame,
            f"GRU treino={treinador.passos_treino} | loss={ultimo_loss if ultimo_loss is not None else -1:.5f}",
            20,
            150,
            cor=(255, 255, 0)
        )

        if abertura is not None:
            desenhar_texto(
                frame,
                f"abertura={abertura:.2f} | aberta_ref={ABERTURA_REF_ABERTA:.2f} | fechada_ref={ABERTURA_REF_FECHADA:.2f}",
                20,
                180
            )

        desenhar_texto(
            frame,
            "Q=sair | A=calibrar aberta | F=calibrar fechada",
            20,
            frame.shape[0] - 20,
            escala=0.55,
            cor=(255, 255, 255),
            espessura=1
        )

        ler_serial(ser)

        cv2.imshow("RTX3060 + YOLO + GRU + Mao Robotica ESP32", frame)

        tecla = cv2.waitKey(1) & 0xFF

        if tecla == ord("q"):
            break

        elif tecla == ord("a"):
            if hand_detectada:
                ABERTURA_REF_ABERTA = ultima_abertura
                print(f"Calibrado ABERTA: {ABERTURA_REF_ABERTA:.3f}")
            else:
                print("Mão não detectada para calibrar aberta.")

        elif tecla == ord("f"):
            if hand_detectada:
                ABERTURA_REF_FECHADA = ultima_abertura
                print(f"Calibrado FECHADA: {ABERTURA_REF_FECHADA:.3f}")
            else:
                print("Mão não detectada para calibrar fechada.")

    print("Encerrando...")
    enviar_comando(ser, "VIS_OFF")
    time.sleep(0.2)

    ser.close()
    cap.release()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()