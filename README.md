# Piloto de navegação · ZED 2i Wide

**Ensaio 5 de 5 · falhou**

2026-12-19T21:00:59 · Hora local do PC  
4 waypoint(s) · DWA com SLAM · Setas em paralelo  
4 de 5 concluídos · 1 falhas de navegação

| Ensaio | Semente | Estado | Pontos | Tempo sim. |
|---|---|---|---|---|
| 1 | 2312 | concluído | 4/4 | 71.7 s |
| 2 | 4781 | concluído | 4/4 | 71.9 s |
| 3 | 10399 | concluído | 4/4 | 72.7 s |
| 4 | 28151 | concluído | 4/4 | 74.7 s |
| 5 | 45137 | falhou | 2/4 | 35.6 s |

### Ensaio 1

5.70 m · ATE 3D · SLAM **0.94 cm** · Odometria **1.00 cm**  
1003 poses comuns · 5 bloqueios · 394 grelhas direcionais

[Ver vídeo](https://raw.githubusercontent.com/Duarte-Diamantino/isaacsim-ugv/codex/piloto-20261219-1952/ensaio-1.mp4)  
[Mapa e trajetórias](ensaio-1.png)  
![Mapa final](ensaio-1.png)

### Ensaio 2

5.70 m · ATE 3D · SLAM **0.86 cm** · Odometria **0.63 cm**  
1026 poses comuns · 3 bloqueios · 418 grelhas direcionais

[Ver vídeo](https://raw.githubusercontent.com/Duarte-Diamantino/isaacsim-ugv/codex/piloto-20261219-1952/ensaio-2.mp4)  
[Mapa e trajetórias](ensaio-2.png)  
![Mapa final](ensaio-2.png)

### Ensaio 3

6.00 m · ATE 3D · SLAM **1.54 cm** · Odometria **1.58 cm**  
1008 poses comuns · 5 bloqueios · 425 grelhas direcionais

[Ver vídeo](https://raw.githubusercontent.com/Duarte-Diamantino/isaacsim-ugv/codex/piloto-20261219-1952/ensaio-3.mp4)  
[Mapa e trajetórias](ensaio-3.png)  
![Mapa final](ensaio-3.png)

### Ensaio 4

5.76 m · ATE 3D · SLAM **1.18 cm** · Odometria **1.22 cm**  
1071 poses comuns · 5 bloqueios · 444 grelhas direcionais

[Ver vídeo](https://raw.githubusercontent.com/Duarte-Diamantino/isaacsim-ugv/codex/piloto-20261219-1952/ensaio-4.mp4)  
[Mapa e trajetórias](ensaio-4.png)  
![Mapa final](ensaio-4.png)

### Ensaio 5

Gravação incompleta ou sem validação. Excluído das médias.

[Ver vídeo](https://raw.githubusercontent.com/Duarte-Diamantino/isaacsim-ugv/codex/piloto-20261219-1952/ensaio-5.mp4)  
[Mapa e trajetórias](ensaio-5.png)  
![Mapa final](ensaio-5.png)

## Variação entre ensaios concluídos

ATE médio do SLAM **1.129 cm** em 4 ensaio(s).  
Desvio padrão amostral 0.306 cm · Margem indicativa de 95% ±0.487 cm.

[Resultados CSV](resultados.csv) · [Estatísticas](estatisticas.json)

Erros de posição 3D face ao Isaac, alinhados pela primeira pose comum. As falhas contam separadamente. A margem de Student pressupõe ensaios independentes com distribuição aproximadamente normal.
