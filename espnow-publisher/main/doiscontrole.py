import pygame
import serial
from time import sleep

# --- Configurações ---
SERIAL_PORT = '/dev/ttyUSB0'  # ATENÇÃO: Verifique a porta
SERIAL_BAUD = 115200
MAX_SPEED = 255
DEADZONE = 0.40  # O valor que você achou bom

# --- Inicialização Serial ---
try:
    ser = serial.Serial()
    ser.baudrate = SERIAL_BAUD
    ser.port = SERIAL_PORT
    ser.open()
    print(f"Porta serial {SERIAL_PORT} aberta.")
except Exception as e:
    print(f"Erro ao abrir a porta serial {SERIAL_PORT}: {e}")
    exit()

# --- Inicialização Pygame e Joysticks ---
pygame.init()
pygame.joystick.init()

# NOVO: Verificar se temos DOIS controles
joystick_count = pygame.joystick.get_count()
if joystick_count < 2:
    print(f"Erro: Encontrado(s) apenas {joystick_count} controle(s).")
    print("Por favor, conecte 2 controles e tente novamente.")
    ser.close()
    pygame.quit()
    exit()

# NOVO: Inicializa ambos os controles
j0 = pygame.joystick.Joystick(0)
j1 = pygame.joystick.Joystick(1)
j0.init()
j1.init()

print(f"Controle 0 (Robô 1): {j0.get_name()}")
print(f"Controle 1 (Robô 2): {j1.get_name()}")

# Janela (necessária para o Pygame)
window = pygame.display.set_mode((300, 300))
pygame.display.set_caption("Controle 2 Robôs")
clock = pygame.time.Clock()

# --- NOVO: Função Helper para processar um controle ---
# Esta função contém toda a lógica de eixos, deadzone, curva e opcode
# que nós ajustamos antes.
def get_robot_commands(joystick, max_speed, deadzone):
    """
    Processa um objeto joystick e retorna (opcode, speedL, speedR)
    """
    # 1. Leitura dos eixos (configuração que funcionou)
    steering = -joystick.get_axis(1) # Y-Esquerdo (Curva)
    throttle = -joystick.get_axis(3) # X-Direito (Aceleração)

    # 2. Aplicando a "Zona Morta" (Deadzone)
    if abs(throttle) < deadzone:
        throttle = 0.0
    if abs(steering) < deadzone:
        steering = 0.0

    # 3. Aplicando a Curva Exponencial (Suavização ^5)
    throttle = throttle**5
    steering = steering**5

    # 4. Cálculo das Velocidades (Mixagem)
    speedR = (throttle - steering) * max_speed
    speedL = (throttle + steering) * max_speed
    speedR = max(min(speedR, max_speed), -max_speed)
    speedL = max(min(speedL, max_speed), -max_speed)

    # 5. Definição do Opcode
    if speedL >= 0 and speedR >= 0:
        opcode = 0  # Frente
    elif speedL <= 0 and speedR <= 0:
        opcode = 3  # Ré
    elif speedL >= 0 and speedR <= 0:
        opcode = 2  # Virar Direita
    else:
        opcode = 1  # Virar Esquerda

    # 6. Garantir valores absolutos (0-255)
    speedL_abs = abs(int(speedL)) & 255
    speedR_abs = abs(int(speedR)) & 255

    # 7. Lógica de "Boost" (Botão 'A')
    if joystick.get_button(6): 
        opcode = 0  # Força "Frente"
        speedL_abs = -255
        speedR_abs = 255
    
    return opcode, speedL_abs, speedR_abs

# --- Loop Principal ---
done = False
while not done:
    try:
        # --- Processamento de Eventos (Sair) ---
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                done = True
            # Se o botão 'Back/View' (6) de QUALQUER controle for pressionado
            elif event.type == pygame.JOYBUTTONDOWN:
                if j0.get_button(7) or j1.get_button(7): 
                    done = True
        
        if done:
            continue

        # --- Processa Robô 1 (usando Controle 0) ---
        op_r1, L_r1, R_r1 = get_robot_commands(j0, MAX_SPEED, DEADZONE)
        
        # --- Processa Robô 2 (usando Controle 1) ---
        op_r2, L_r2, R_r2 = get_robot_commands(j1, MAX_SPEED, DEADZONE)

        # --- Envio dos Pacotes ---
        
        # Pacote para o Robô 1: [ID=1, OPCODE, SPEED_L, SPEED_R]
        packet_robo1 = bytearray([1, op_r1, L_r1, R_r1])
        ser.write(packet_robo1)
        
        # Pacote para o Robô 2: [ID=2, OPCODE, SPEED_L, SPEED_R]
        packet_robo2 = bytearray([2, op_r2, L_r2, R_r2])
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