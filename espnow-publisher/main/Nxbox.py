import pygame
import serial
from time import sleep

# --- Configurações ---
SERIAL_PORT = '/dev/ttyUSB0'  # ATENÇÃO: Verifique se esta é a porta correta
SERIAL_BAUD = 115200
MAX_SPEED = 70  # Velocidade máxima (0-255). Pode aumentar para 100-150.
DEADZONE = 0.40 # Zona morta para o analógico não "tremer"

# --- Inicialização Serial (Mesma de antes) ---
try:
    ser = serial.Serial()
    ser.baudrate = SERIAL_BAUD
    ser.port = SERIAL_PORT
    ser.open()
    print(f"Porta serial {SERIAL_PORT} aberta com sucesso.")
except Exception as e:
    print(f"Erro ao abrir a porta serial {SERIAL_PORT}: {e}")
    exit()

# --- Inicialização Pygame e Joystick ---
pygame.init()
pygame.joystick.init() # NOVO: Inicializa o módulo de joystick

# Verifica se algum controle está conectado
joystick_count = pygame.joystick.get_count()
if joystick_count == 0:
    print("Erro: Nenhum controle detectado! Conecte um controle e tente novamente.")
    ser.close()
    pygame.quit()
    exit()

# Pega o primeiro controle encontrado
joystick = pygame.joystick.Joystick(0)
joystick.init()
print(f"Controle detectado: {joystick.get_name()}")

# Janela (necessária para o Pygame capturar eventos)
window = pygame.display.set_mode((300, 300))
pygame.display.set_caption("Controle Robôs")
clock = pygame.time.Clock()

# --- Variáveis de Controle ---
done = False

print("Controle iniciado. Use o analógico esquerdo para mover.")
print("Aperte 'A' para Boost e 'Back/View' (botão com <) para sair.")

# --- Loop Principal ---
while not done:
    try:
    # NOVO: É necessário processar a fila de eventos do Pygame
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                done = True
            # Detecta se o botão de sair foi pressionado
            elif event.type == pygame.JOYBUTTONDOWN:
                if joystick.get_button(6): # Botão "Back/View" (o da esquerda, com <)
                    done = True
    
        if done:
            continue

        # --- Lógica de Controle (Analógico) ---
        
        # NOVO: Leitura direta dos eixos do analógico (valores de -1.0 a 1.0)
        # Eixo 1 (Y do Analógico Esquerdo): Cima (-1.0) / Baixo (1.0)
        # Eixo 0 (X do Analógico Esquerdo): Esquerda (-1.0) / Direita (1.0)
        
    # --- Lógica de Controle (Analógico) ---
        
        # 1. Leitura direta dos eixos
        steering = -joystick.get_axis(1) # Y Analógico Esquerdo
        throttle = -joystick.get_axis(3) # X Analógico Direito

        # 2. Aplicando a "Zona Morta" (Deadzone)
        if abs(throttle) < DEADZONE:
            throttle = 0.0
        if abs(steering) < DEADZONE:
            steering = 0.0

    # 3. NOVO: Aplicando a Curva Exponencial (Suavização)
    # Usamos (valor * valor * valor), ou seja, valor^3.
    # Isso faz com que valores baixos (ex: 0.2) fiquem muito baixos (0.2*0.2*0.2 = 0.008)
    # mas valores altos (1.0) permaneçam (1.0*1.0*1.0 = 1.0)
        # Isso suaviza o centro do controle, mantendo a potência máxima.
        throttle = throttle * throttle * throttle * throttle * throttle # <--- MUDANÇA 2: Agora é ^5
        steering = steering * steering * steering * steering * steering # <--- MUDANÇA 2: Agora é ^5
        

    



    # --- Cálculo das Velocidades (Mixagem Arcade) ---
    # A lógica de mixagem continua a mesma
        speedR = (throttle - steering) * MAX_SPEED
        speedL = (throttle + steering) * MAX_SPEED
        
        # Limita as velocidades ao máximo/mínimo
        speedR = max(min(speedR, MAX_SPEED), -MAX_SPEED)
        speedL = max(min(speedL, MAX_SPEED), -MAX_SPEED)

        # --- Definição do Opcode (Lógica original mantida) ---
        if speedL >= 0 and speedR >= 0:
            opcode = 0  # Frente
        elif speedL <= 0 and speedR <= 0:
            opcode = 3  # Ré
        elif speedL >= 0 and speedR <= 0:
            opcode = 2  # Virar Direita
        else:
            opcode = 1  # Virar Esquerda

        # Garantir que as velocidades sejam valores absolutos de 8 bits (0-255)
        speedL_abs = abs(int(speedL)) & 255
        speedR_abs = abs(int(speedR)) & 255

        # --- Lógica de "Boost" (Botão 'A') ---
        # NOVO: Verifica se o botão 'A' (índice 0) está pressionado
        if joystick.get_button(0): 
            opcode = 0  # Força "Frente"
            speedL_abs = 255
            speedR_abs = -255

    # --- Envio dos Pacotes (Mesmo de antes) ---
    
    # Pacote para o Robô 1: [ID, OPCODE, SPEED_L, SPEED_R]
        packet_robo1 = bytearray([1, opcode, speedL_abs, speedR_abs])
        ser.write(packet_robo1)
        
        # Pacote para o Robô 2: [ID, OPCODE, SPEED_L, SPEED_R]
        packet_robo2 = bytearray([2, opcode, speedL_abs, speedR_abs])
        ser.write(packet_robo2)

        # Atualiza a tela e controla o FPS
        pygame.display.flip()
        clock.tick(30) # Envia comandos 30 vezes por segundo

    except Exception as e:
        print(f"Erro no loop principal: {e}")
        break

# --- Finalização ---
print("Encerrando...")
# Envia um último comando de parada para ambos os robôs
ser.write(bytearray([1, 0, 0, 0])) 
ser.write(bytearray([2, 0, 0, 0]))
ser.close()
pygame.quit()