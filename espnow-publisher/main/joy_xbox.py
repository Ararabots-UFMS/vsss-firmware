import pygame
import serial
from time import sleep

# --- Configurações ---
# ATENÇÃO: Verifique se esta é a porta correta do seu ESP32 Transmissor
SERIAL_PORT = '/dev/ttyUSB0' 
SERIAL_BAUD = 115200
MAX_SPEED = 70  # Velocidade máxima (0-255)

# --- Inicialização Serial ---
try:
    ser = serial.Serial()
    ser.baudrate = SERIAL_BAUD
    ser.port = SERIAL_PORT
    ser.open()
    print(f"Porta serial {SERIAL_PORT} aberta com sucesso.")
except Exception as e:
    print(f"Erro ao abrir a porta serial {SERIAL_PORT}: {e}")
    print("Verifique a porta e as permissões, e tente novamente.")
    exit()

# --- Inicialização Pygame ---
pygame.init()
window = pygame.display.set_mode((300, 300))
pygame.display.set_caption("Controle Robôs")
clock = pygame.time.Clock()

# --- Variáveis de Controle ---
accelX = 0
accelY = 0
done = False

print("Controle iniciado. Use as setas para mover. 'Q' para sair.")
print("Ambos os robôs (ID 1 e ID 2) receberão os mesmos comandos.")

# --- Loop Principal ---
while not done:
    try:
        # --- Leitura de Teclas ---
        pygame.event.get()
        keys = pygame.key.get_pressed()

        # Sair do programa
        if keys[pygame.K_q]:
            done = True
            continue

        # --- Lógica de Aceleração (igual ao seu código) ---
        axisY = keys[pygame.K_RIGHT] * -1.0 + keys[pygame.K_LEFT] * 1.0
        axisX = keys[pygame.K_UP] * 1.0 + keys[pygame.K_DOWN] * -1.0

        if abs(axisX) > 0.01:
            if abs(accelX) > 500.0:
                accelX = 500.0 if accelX > 0 else -500.0
            else:    
                accelX += axisX * 25
        else:
            accelX = 0

        if abs(axisY) > 0.01:
            accelY += -axisY * 50
            if abs(accelY) > 1000.0: 
                accelY = 1000.0 if accelY > 0 else -1000.0
        else:
            if abs(accelY) - 200 < 0:
                accelY = 0
            else:
                accelY = (accelY - 200.0) if accelY > 0 else (accelY + 200.0)

        _accelX = accelX * (0.002) * MAX_SPEED
        _accelY = accelY * (0.001) * MAX_SPEED

        speedR = _accelY + _accelX
        speedL = _accelY - _accelX

        # --- Definição do Opcode (igual ao seu código) ---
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

        # --- Lógica de "Boost" (Corrigida) ---
        if keys[pygame.K_SPACE]:
            opcode = 0  # Força "Frente"
            speedL_abs = 255
            speedR_abs = 255

        # --- Envio dos Pacotes ---
        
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