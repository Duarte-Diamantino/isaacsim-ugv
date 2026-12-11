import select
import sys
import termios
import tty
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

HELP = '''UGV: W frente | S tras | A frente/esquerda | D frente/direita
Z tras/esquerda | C tras/direita | ESPACO ou X parar | +/- 0.25 m/s (max 13 km/h) | Q sair
1 dianteira | 2 diagonais | 3 caranguejo | 4 circulo
Modo 2: A/D escolhem a diagonal; W/S avancam/recuam nessa direcao.
Modo 3: W desloca para a esquerda; A orienta os eixos em sentidos opostos.
Modo 4: A/D rodam no sitio em sentidos opostos.
Servos: 5 RX inclinacao | 6 TX inclinacao | 7 RX polarizacao | 8 TX polarizacao
U diminui 5 graus | I aumenta 5 graus | 0 leva o servo selecionado a zero
Mantem a tecla premida. Sem repeticao de teclas, o UGV para automaticamente.
Topico: /ugv/keyboard (std_msgs/msg/String)'''

def main(args=None):
    if not sys.stdin.isatty():
        raise RuntimeError('Abre este comando num terminal interativo Ubuntu.')
    rclpy.init(args=args)
    node=Node('ugv_keyboard')
    pub=node.create_publisher(String,'/ugv/keyboard',10)
    original=termios.tcgetattr(sys.stdin)
    print(HELP,flush=True)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            rclpy.spin_once(node,timeout_sec=0)
            if not select.select([sys.stdin],[],[],.05)[0]:
                continue
            key=sys.stdin.read(1).lower()
            if key in ('q','\x03'):
                break
            if key in 'wsadz c+x-=123456780ui':
                pub.publish(String(data=key))
    except KeyboardInterrupt:
        pass
    finally:
        termios.tcsetattr(sys.stdin,termios.TCSADRAIN,original)
        for _ in range(3):
            pub.publish(String(data=' '));rclpy.spin_once(node,timeout_sec=.03)
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


