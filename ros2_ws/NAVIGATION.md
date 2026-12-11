# Navegacao beta: DWA + modos discretos

1. Reiniciar Isaac Sim com `start_isaac_ros.bat` para carregar o novo exportador
   da nuvem de pontos e o watchdog de comandos.
2. Fechar o teleop antigo (Q). No Ubuntu: `bash /mnt/c/isaacsim/ros2_ws/teleop.bash`.
3. Abrir `start_dashboard.bat` e http://127.0.0.1:8899.
4. Escolher Floresta USD. Duplo clique no mapa ou preencher X/Y World.
5. Carregar em Autonomo. Manual, Parar ou qualquer tecla do teleop cancela.

O controlador arranca sempre em manual. Nao recupera automaticamente uma missao
de uma execucao anterior. Um lock impede duas instancias do keyboard_controller.
Nao executar joint_command ou outros publicadores de movimento em paralelo.

## Comportamento

- DWA local amostra velocidades atingiveis desde a velocidade medida, com
  aceleracao de 0,30 m/s2, limite autonomo 0,5 m/s, horizonte 2 s e cauda de travagem.
- Modos 1 dianteira, 2 diagonal, 3 lateral, 4 rotacao no sitio.
- Antes de mudar os angulos: travar, esperar imobilidade, orientar rodas,
  confirmar os joints e so depois dar propulsao.
- Avalia apoios das quatro rodas, estabilidade quase estatica, barriga e
  envelopes atuais das antenas ao longo de cada trajeto.
- Desconhecido ou vermelho bloqueia. Penaliza amarelo e mudancas de modo.
- Se nao ha progresso seguro, pode recuar ate 35 cm (uma vez por destino),
  apenas com cobertura conhecida atras. Depois volta a avaliar.
- Sem leitura recente, sem joints, sem destino ou planeamento lento: velocidade zero.
  O relay Windows tambem manda zero se nao recebe velocidade durante 0,6 s.

## Dados e limites desta beta

A passagem usa pontos observados pela ZED simulada e sete cameras de profundidade
proxima (128 x 128), guardando ate 4 segundos de
observacoes em memoria. Nao consulta a malha USD para descobrir obstaculos.
As cameras adicionais observam os quatro cantos junto as rodas, a zona das
antenas (duas) e o espaco debaixo do chassis (uma). Sao sensores virtuais novos,
nao funcionalidades da ZED. Os pontos do proprio UGV sao removidos pela etiqueta
`ugv_self`; obstaculos e oclusoes continuam presentes. Nao se preenchem buracos
com a geometria do terreno. Se uma zona continua sem cobertura, bloqueia.
As cameras sao criadas na camada de sessao ao abrir `run_ugv.py`, sem alterar o USD
original. A janela "ZED + profundidade proxima" indica quantos sensores dao pontos.
Em manual, os sete render products adicionais ficam sem atualizacoes e a analise
de terreno fica suspensa. A ZED/SLAM mantem o funcionamento habitual. Para inspecao
em teleop, ativar "Ativar sensores proximos em manual (mais pesado)".
Em autonomo sao capturados quatro frames de atualizacao por ciclo de 250 ms;
nao se renderizam os sete sensores continuamente. Os pontos visuais comecam ocultos.
A memoria conserva um unico ponto medido recente por voxel, sem concatenar todas
as nuvens repetidas dos ultimos quatro segundos.
Esta memoria curta pressupoe obstaculos estaticos (pedras/terreno).

A pose World e velocidade ainda vem do simulador, nao do SLAM ou GNSS. O mapa
aereo serve de fundo para selecionar coordenadas. Mapas SLAM importados nao podem
enviar destinos ate haver um alinhamento de referenciais.

Nao e ainda Nav2 nem um planeador global: pode parar em minimos locais, nao descobre
uma rota longa a volta do lago. O modelo de direcao/derrapagem e a margem de
estabilidade precisam de validacao no Isaac; os testes sinteticos nao demonstram
que o veiculo nunca tomba. Nao usar esta beta num veiculo fisico.

## ROS

- `/ugv/control_mode` std_msgs/String: `manual` ou `auto`.
- `/ugv/goal` geometry_msgs/PoseStamped: frame_id **World**, position.x/y em metros.
- `/ugv/navigation_status` std_msgs/String: JSON com estado, motivo, modo e destino.
- `/ugv/keyboard`: mantem o teleop e os servos existentes.
- `/ugv/joint_command`: continua com um unico dono, keyboard_controller.

Enviar um destino ROS nao ativa movimento; depois e necessario selecionar auto.
O painel usa uma caixa de comandos local validada, consumida pelo mesmo controlador.

Testes: `cd /mnt/c/isaacsim/ros2_ws && python3 -m unittest test_local_dwa -v`.
