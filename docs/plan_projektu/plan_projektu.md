---
title: "Harmonogram Projektu: Dron Rozpoznawczy"
author: Julian Metzger
date: "2026-02-26"
geometry: margin=2cm
lang: pl-PL
---

# Temat: Autonomiczny dron rozpoznawczy z systemem omijania przeszkód

#### Cel projektu: Zaprojektowanie i budowa lekkiego drona opartego na mikrokontrolerze STM32F411, wykorzystującego macierzowe czujniki czasu lotu (ToF) do aktywnego omijania przeszkód.

## Harmonogram projektu:

1. Etap 1 (do 30 marca):
    - Schemat ideowy PCB.
    - Schemat płytki PCB.
    - Konfiguracja STM32F411
    - Początkowa implementacja sterowników do sensorów i silników.
    - zaprojektowanie i wydruk obudowy drona.
    - implementacja algorytmu fuzji pomiarów z sensorów oraz algorytmów filtrujących.
    - zamówienie komponentów i płytki pcb.

2. Etap 2 (do 30 kwietnia):
    - symulacja pilota RF przez program na komputerze interfejsem UART.
    - Testy komunikacji z sensorami.
    - Testy GPS.
    - Testy z jednym silnikiem na hamowni.
    - złożenie płytki pcb.

3. Etap 3 (do 30 maja):
    - złożenie finalnej wersji drona.
    - implementacja rzeczywistej kontroli pilotem.
    - implementacja procedur awaryjnych (awaryjne lądowanie, awaryjne przejęcie kontroli).
    - kalibracja algorytmu PID w 3 osiach (Roll, Pitch i Yaw).
    - implementacja samodzielnego utrzymywania wysokości przez drona.
    - implementacja trybu autonomicznego omijania przeszkód w drodze do celu.

### Specyfikacja sprzętowa:

- MCU: STM32F411CEU6.

- Napęd: 4-in-1 ESC (DShot600) + 4 * silniki BLDC 1404.

- Zasilanie: Pakiet 3S LiPo (monitoring napięcia przez ADC).

- Nawigacja: GPS (BN-220), IMU (MPU-6050), Barometr (BMP280), Kompas (QMC-5883L).

- Detekcja przeszkód: Macierz ToF 8x8 + ToF punktowy (wysokościomierz).

![Schemat blokowy komponentów drona](schemat_blokowy_komponentow_drona.png)
> Schemat blokowy komponentów drona
