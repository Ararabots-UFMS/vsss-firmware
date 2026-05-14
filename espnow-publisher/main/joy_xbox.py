import pygame
import serial
from time import sleep

# --- Configurações ---
SERIAL_PORT = '/dev/ttyUSB0' 
SERIAL_BAUD = 115200
MAX_SPEED = 70 

# --- Inicialização Serial ---
try:
    ser = serial.Serial()
    ser.baudrate = SERIAL_BAUD
    ser.port = SERIAL_PORT
    ser.open()
    print(f"Porta serial {SERIAL_PORT} aberta.")
except Exception as e:
    print(f"Erro serial: {e}")
    exit()

pygame.init()
window = pygame.display.set_mode((300, 300))
pygame.display.set_caption("Controle WASD")
clock = pygame.time.Clock()

accelX = 0
accelY = 0
done = False

print("Controle iniciado. Use WASD para mover. 'Q' para sair.")

while not done:
    try:
        pygame.event.get()
        keys = pygame.key.get_pressed()

        if keys[pygame.K_q]:
            done = True
            continue

        # --- Lógica WASD ---
        # W e S controlam o eixo X (Frente/Trás)
        # A e D controlam o eixo Y (Esquerda/Direita)[cite: 2]
        axisY = keys[pygame.K_d] * -1.0 + keys[pygame.K_a] * 1.0
        axisX = keys[pygame.K_w] * 1.0 + keys[pygame.K_s] * -1.0

        # Print de depuração no terminal
        if axisX != 0 or axisY != 0:
            cmd = []
            if keys[pygame.K_w]: cmd.append("W")
            if keys[pygame.K_s]: cmd.append("S")
            if keys[pygame.K_a]: cmd.append("A")
            if keys[pygame.K_d]: cmd.append("D")
            print(f"Teclas: {'+'.join(cmd)} | X: {axisX} Y: {axisY}")

        # --- Lógica de Aceleração (Original) ---[cite: 2]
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

        # --- Opcode e Velocidade ---[cite: 2]
        if speedL >= 0 and speedR >= 0:
            opcode = 0
        elif speedL <= 0 and speedR <= 0:
            opcode = 3
        elif speedL >= 0 and speedR <= 0:
            opcode = 2
        else:
            opcode = 1

        speedL_abs = abs(int(speedL)) & 255
        speedR_abs = abs(int(speedR)) & 255

        # --- Envio dos Pacotes ---[cite: 2]
        packet_robo1 = bytearray([2, opcode, speedL_abs, speedR_abs])
        ser.write(packet_robo1)
        
        packet_robo2 = bytearray([3, opcode, speedL_abs, speedR_abs])
        ser.write(packet_robo2)

        pygame.display.flip()
        clock.tick(30) 

    except Exception as e:
        print(f"Erro: {e}")
        break

print("Encerrando...")
ser.write(bytearray([1, 0, 0, 0])) 
ser.write(bytearray([2, 0, 0, 0]))
ser.close()
pygame.quit()