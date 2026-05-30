# Sprawozdanie z Projektu: Etap 3
**Temat:** Integracja systemów, sterowanie radiowe i stabilizacja lotu.
**Autor:** Julian
**Data:** 29 maja 2026

## 1. Wstęp i Podsumowanie Prac
Etap trzeci skupiał się na ostatecznym połączeniu warstwy sprzętowej z oprogramowaniem sterującym. Głównym celem było uruchomienie komunikacji z aparaturą RC, kalibracja napędów oraz wdrożenie algorytmów fuzji czujników i stabilizacji PID. Mimo rezygnacji z modułu automatycznego omijania przeszkód (z powodów ograniczeń czasowych), dron osiągnął pełną sprawność w trybie sterowania manualnego ze wspomaganiem stabilizacji.

## 2. Złożenie Finalnej Wersji Drona
Konstrukcja mechaniczna została oparta na modułowych ramionach z PETG połączonych rurkami z włókna węglowego. Wewnątrz obudowy umieszczono autorski stos trzech płytek PCB (Power, MCU, Sensors).

### 2.1. Dokumentacja Wizualna
*   **Zdjęcie 1: Rzeczywisty prototyp**
    *(Tutaj należy umieścić zdjęcie drona gotowego do lotu ze śmigłami)*
*   **Zdjęcie 2: Przekrój CAD z opisem komponentów**
    *(Tutaj należy umieścić render z CAD z etykietami: STM32F411, MPU6050, ESC 4-in-1, Odbiornik ELRS, Antena, Sensory ToF)*

## 3. Implementacja Sterowania Radiowego (RC)
System sterowania został zrealizowany przy użyciu aparatury **RadioMaster Pocket** oraz odbiornika **ExpressLRS** komunikującego się z STM32 przez protokół **CRSF** (420000 baud, USART6).

### 3.1. Logika Sterowania i Mapowanie Kanałów
Zastosowano standard mapowania **AETR** (Aileron, Elevator, Throttle, Rudder). Sygnał z odbiornika jest dekodowany w przerwaniu, a następnie przeliczany na zadane kąty nachylenia (Setpoint) dla regulatora PID.

**Funkcje przełączników:**
*   **SA (CH5)**: **Arming** – Przełącznik bezpieczeństwa. Tylko w pozycji górnej silniki mogą wystartować.
*   **SB (CH6)**: **Tryby Lotu (3-pozycyjny)**:
    *   Dół: Tryb **Manualny** (pełna kontrola pilota ze stabilizacją PID).
    *   Środek: Tryb **Autonomiczny** (Placeholder pod przyszły rozwój).
    *   Góra: Tryb **Kalibracji ESC**.
*   **SD (CH8)**: **Procedura Awaryjna** – Placeholder dla funkcji automatycznego lądowania.
*   **SE (CH9)**: **Buzzer** – Zdalne włączanie sygnału dźwiękowego (ułatwia odnalezienie drona).

### 3.2. Wideo z testów funkcjonalnych
*(W załączniku dołączono filmik udowadniający funkcjonalność drona: uzbrajanie, reakcję na drążki oraz działanie buzzera)*

## 4. Kluczowe Funkcjonalności Programowe

### 4.1. Kalibracja ESC
Zaimplementowano dedykowany tryb "Passthrough", aktywowany przełącznikiem **SB** (pozycja górna). Pozwala on na bezpośrednie przesyłanie surowego sygnału gazu do wszystkich regulatorów jednocześnie. Proces ten wyrównał punkty startowe wszystkich silników, eliminując problem nierównego startu (deadband).

### 4.2. Algorytm PID (Stabilizacja)
Wdrożono trzy niezależne pętle regulatorów PID (dla osi Roll, Pitch i Yaw). 
*   **P (Proportional)**: Odpowiada za szybkość powrotu do poziomu.
*   **I (Integral)**: Niweluje błędy wynikające z nierównego środka ciężkości.
*   **D (Derivative)**: Tłumi oscylacje i wygładza reakcję drona.
Obliczenia odbywają się z częstotliwością **100Hz**, co zapewnia płynność sterowania.

### 4.3. Samodzielne Utrzymywanie Wysokości (Altitude Hold)
Dron wykorzystuje fuzję danych z **barometru BMP280** oraz **czujnika ToF1 (VL6180X)**. Przy niskich wysokościach (do 25cm) priorytet ma precyzyjny czujnik laserowy, powyżej tej granicy system płynnie przełącza się na odczyty ciśnienia atmosferycznego, co pozwala na stabilny zawis bez ciągłej korekty drążkiem gazu.

### 4.4. Procedury Awaryjne
System monitoruje stan połączenia z aparaturą. W przypadku utraty sygnału (Failsafe) lub przełączenia przełącznika **SD**, zaimplementowano placeholder funkcji bezpiecznego lądowania (Emergency Landing), która docelowo ma obniżać obroty silników w sposób kontrolowany.

## 5. Napotkane Problemy i Rozwiązania
*   **Blokada szyny I2C**: Rozwiązano poprzez sekwencyjne wybudzanie czujników ToF (zmiana adresu VL6180X na 0x30 przed uruchomieniem VL53L5CX).
*   **Offset Amperomierza**: Skorygowano programowo stały błąd pomiaru (2.0A), co pozwoliło na rzetelny odczyt zużycia energii w GUI.
*   **Inwersja osi**: Poprawiono znaki w mikserze silników typu X-Quad, dopasowując je do fizycznej orientacji kontrolera lotu.

## 6. Wnioski
Dron w obecnej konfiguracji jest w pełni sterowalną platformą latającą z działającą telemetrią i stabilizacją. Mimo braku autonomicznego omijania przeszkód, system sensorów (laserowe czujniki odległości, GPS, magnetometr) przesyła poprawne dane do stacji naziemnej, co stanowi solidną bazę do dalszego rozwoju oprogramowania autonomicznego.

---

**Podpisano:**
*Julian*
