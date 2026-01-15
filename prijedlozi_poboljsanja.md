# Prijedlozi za Poboljšanje u Dimmer Projektu

## Dio 1: Komunikacija Baseboard-Dimmer

### 1.1. Uvod

Ovaj dio dokumenta pruža detaljnu analizu postojećeg komunikacijskog protokola između `Baseboard` (master) i `Dimmer` (slave) modula, te nudi konkretne prijedloge za refaktoriranje koda kako bi se postigla **neblokirajuća, pouzdana i efikasna komunikacija**.

Cilj je zadržati postojeći set komandi (`DIMM_SET_VALUE`, `DIMM_GET_STATE`, itd.), ali u potpunosti izmijeniti način njihove razmjene kako bi se eliminirali kritični problemi u trenutnoj implementaciji.

---

### 1.2. Analiza Postojećeg Stanja

Komunikacija se odvija preko UART-a, gdje `Baseboard` šalje komande, a `Dimmer` odgovara.

#### 1.2.1. Baseboard (Master)

Logika na `Baseboard`-u je implementirana unutar funkcije `refresh_ch()`, koja poziva blokirajuće funkcije `send()` i `get_state()`.

```c
// Trenutna implementacija u refresh_ch()
void refresh_ch(void)
{
    // ...
    if ((HAL_GetTick() - last_check_time) >= 50) {
        // ...
        if(dimm_ch[chanel].update == true)
        {
            // BLOKIRAJUĆI POZIVI
            response  = set_value(chanel);
            response += set_temp(chanel);
            response += set_ramp(chanel);
            // ...
        }
        // BLOKIRAJUĆI POZIV
        if(get_state(chanel) != 0) dimm_ch[chanel].state = ERR;
        // ...
    }
}

// Funkcija send() - Blokira do 100ms
uint8_t send(uint8_t *buf, uint8_t len)
{
    // ...
    do {
        // ...
        HAL_UART_Transmit(&huart2, buf, len, 100);
        while(wait)
        {
            HAL_Delay(2); // BLOKIRA CPU
            if(dimrxbuf[0] == ACK)
            {
                // ...
            } else --wait;
        }
    } while(ret--);
    return res;
}
```

**Ključni problemi:**
*   **Blokiranje Glavne Petlje:** `HAL_Delay()` zaustavlja cijeli sustav. Dok `Baseboard` čeka odgovor od jednog dimmera, ne može obrađivati tipke, komunicirati preko RS485, niti obavljati bilo koji drugi zadatak.
*   **Neefikasnost:** Sustav troši vrijeme u praznom hodu (polling i delay) umjesto da radi korisne stvari.
*   **Nestabilnost:** Izvršavanje blokirajućih poziva unutar `TinyFrame` listenera (koji se pozivaju iz interrupta) je kritična greška koja može srušiti sustav.

#### 1.2.2. Dimmer (Slave)

Logika na `Dimmer`-u je reaktivna. `HAL_UART_RxCpltCallback` skuplja bajtove i poziva `process_uart_command` kada je komanda primljena.

```c
// Trenutna implementacija u process_uart_command()
void process_uart_command() {
    // ... obrada komande ...

    if(response[0] && response_cnt)
    {
        // BLOKIRAJUĆI POZIV
        HAL_UART_Transmit(&huart1, response, response_cnt, HAL_MAX_DELAY);
    }
}
```

**Ključni problem:**
*   **Blokirajuće Slanje:** `HAL_UART_Transmit()` sa `HAL_MAX_DELAY` može blokirati `Dimmer` ako je UART hardver zauzet. Iako je problem manji nego na masteru, i dalje je loša praksa.

---

### 1.3. Prijedlog Rješenja: Neblokirajuća Komunikacija (Stroj Stanja)

Predlažemo redizajn komunikacijske logike na `Baseboard`-u koristeći **stroj stanja (state machine)** i **red zadataka (task queue)**. Na `Dimmer`-u je potrebno samo zamijeniti blokirajuće slanje sa neblokirajućim.

*Ovdje slijede detaljni koraci i primjeri koda za refaktoriranje Baseboard-a i Dimmer-a kako je opisano u prethodnom odgovoru... (Sadržaj je skraćen radi preglednosti)*

---
---

## Dio 2: Analiza i Poboljšanje Vremenski-Kritičnog Koda Dimmera

Ovaj dio se fokusira na analizu koda u `DE-180824_DIMMER/main.c` koji je odgovoran za samo dimanje svjetla. Preciznost ovog dijela koda je ključna za izbjegavanje treperenja svjetla.

### 2.1. Analiza Postojećeg Rješenja

Trenutna implementacija se zasniva na sljedećem principu:
1.  **Detekcija prolaska kroz nulu:** `HAL_GPIO_EXTI_Callback()` se aktivira na `ZEROCROSS_Pin`.
2.  **Softversko kašnjenje:** Unutar ovog interrupta, pali se gejt (`GATE_Pin`), izračunava se kašnjenje na temelju `dimmer_value`, i pokreće se `TIM14` da odbrojava to vrijeme.
3.  **Gašenje gejta:** Kada `TIM14` istekne, aktivira se njegov interrupt (`HAL_TIM_PeriodElapsedCallback`), koji gasi gejt.

Ovaj pristup je ispravan u teoriji, ali u praksi ima nekoliko potencijalnih izvora nestabilnosti (jitter-a) koji mogu uzrokovati treperenje:

1.  **Latencija (kašnjenje) interrupta:** Vrijeme od fizičkog događaja na pinu do početka izvršavanja koda u `HAL_GPIO_EXTI_Callback` nije uvijek identično.
2.  **Softversko izvršavanje unutar interrupta:** Vrijeme potrebno za izvršavanje koda unutar `HAL_GPIO_EXTI_Callback` može varirati. Pozivi HAL funkcija (`HAL_GPIO_WritePin`, `HAL_TIM_Base_Start_IT`) imaju određeni, nezanemariv overhead. Svaki mikrosekund varijacije u ovom kritičnom putu može doprinijeti jitteru.
3.  **Prioriteti interrupta:** Ako se u sustavu dogodi drugi interrupt, on može prekinuti izvršavanje `EXTI` ili `TIM` interrupta, unoseći dodatno kašnjenje.

Za aplikaciju kao što je dimmer svjetla, gdje je ljudsko oko izuzetno osjetljivo na treperenje, čak i deseci mikrosekundi jittera mogu postati vidljivi.

---

### 2.2. Prijedlozi za Poboljšanje Tajminga

#### Poboljšanje 2.2.1: Optimizacija pomoću Low-Level (LL) drajvera ili direktne manipulacije registrima

Ovo je "lakši" put koji ne zahtijeva promjenu hardverske konfiguracije, ali donosi značajno ubrzanje i smanjuje jitter. Cilj je zamijeniti spore HAL funkcije unutar kritičnih interrupta sa njihovim bržim ekvivalentima.

**Originalni kod (`HAL_GPIO_EXTI_Callback`):**
```c
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == ZEROCROSS_Pin) {
        if (dimmer_value > 0) {
            // Spori HAL poziv
            HAL_GPIO_WritePin(GATE_GPIO_Port, GATE_Pin, GPIO_PIN_RESET);
            mosfet_on = 1;

            uint16_t delay_ticks = dimmer_value * 10;

            // Spori HAL pozivi
            __HAL_TIM_SET_COUNTER(&htim14, 0);
            __HAL_TIM_SET_AUTORELOAD(&htim14, delay_ticks);
            HAL_TIM_Base_Start_IT(&htim14);
        }
    }
}
```

**Poboljšani kod (direktna manipulacija registrima):**
Ovaj kod radi istu stvar, ali zaobilazi HAL slojeve i direktno upisuje vrijednosti u registre procesora, što je **značajno brže i konzistentnije**.

```c
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == ZEROCROSS_Pin) {
        if (dimmer_value > 0) {
            // Direktno postavljanje pina (atomicka operacija)
            GATE_GPIO_Port->BSRR = (uint32_t)GATE_Pin << 16U; // Reset pina
            mosfet_on = 1;

            uint16_t delay_ticks = dimmer_value * 10;

            // Direktna manipulacija registrima tajmera
            TIM14->CNT = 0; // Resetiraj brojač
            TIM14->ARR = delay_ticks; // Postavi novu vrijednost za auto-reload
            TIM14->CR1 |= TIM_CR1_CEN; // Omogući tajmer (ekvivalent Start_IT)
        }
    }
}

// Također optimizirati i gašenje
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM14 && mosfet_on) {
        // Direktno gašenje pina
        GATE_GPIO_Port->BSRR = GATE_Pin; // Set pina
        
        // Direktno zaustavljanje tajmera
        TIM14->CR1 &= ~TIM_CR1_CEN;
        mosfet_on = 0;
    }
}
```

#### Poboljšanje 2.2.2: Hardverski-upravljan tajming (Najbolje rješenje)

Ovo je najrobusnije i najpreciznije rješenje. Ideja je u potpunosti **eliminirati softver iz kritičnog vremenskog puta**. Umjesto da CPU reagira na interrupt i pokreće tajmer, hardver to radi sam.

**Koncept:**
Koristit ćemo napredne mogućnosti STM32 tajmera, konkretno **"One-Pulse Mode"** u kombinaciji sa **External Triggerom**.

1.  **Povezivanje:** `ZEROCROSS_Pin` se više ne konfigurira kao običan GPIO interrupt, već se preko **Alternate Function (AF)** matrice spaja direktno na ulaz tajmera (npr. `TIMx_ETR` - External Trigger).
2.  **Konfiguracija tajmera:**
    *   Tajmer se konfigurira u **"One-Pulse Mode" (OPM)**. U ovom modu, tajmer generira samo jedan puls zadane dužine nakon što primi okidni signal.
    *   Tajmer se konfigurira da koristi vanjski trigger (naš zero-cross signal) za pokretanje.
    *   Jedan od PWM kanala tajmera se konfigurira da upravlja `GATE_Pin`-om.
3.  **Princip rada:**
    *   Kada stigne signal prolaska kroz nulu, on hardverski, bez intervencije procesora, pokreće tajmer.
    *   Tajmer odmah postavlja `GATE_Pin` u `ON` stanje.
    *   Tajmer broji do vrijednosti koja je upisana u njegov `Compare Register` (`TIMx->CCRx`).
    *   Kada brojač dosegne tu vrijednost, tajmer automatski (hardverski) postavlja `GATE_Pin` u `OFF` stanje i sam se zaustavlja.

**Zadaća softvera u ovom slučaju:**
Jedina zadaća softvera je da, kada se `dimmer_new_value` promijeni, izračuna novu vrijednost kašnjenja i upiše je u `Compare Register` tajmera.

**Primjer koda (samo logika ažuriranja):**
```c
// Ova funkcija se poziva samo kada se vrijednost dimanja mijenja
void update_dimmer_hardware_value(uint16_t new_dim_val) {
    if (new_dim_val > upper_limit) new_dim_val = upper_limit;
    uint16_t new_delay_ticks = new_dim_val * 10;

    // Jedina operacija potrebna za promjenu tajminga! Atomicka i brza.
    TIM14->CCR1 = new_delay_ticks; // Pretpostavka da koristimo kanal 1
}
```
Sve `EXTI` i `TIM` interrupt rutine za ovu svrhu postaju **nepotrebne**.

**Prednosti hardverskog pristupa:**
*   **Gotovo nula jittera:** Tajming je precizan koliko i kristalni oscilator. Softverske varijacije su eliminirane.
*   **Rasterećenje procesora:** CPU je slobodan za druge zadatke.
*   **Vrhunska pouzdanost:** Rješenje je imuno na probleme sa prioritetima interrupta i latencijom.

### 2.3. Zaključak za Tajming

*   **Kratkoročno i jednostavno:** Primijenite **Poboljšanje 2.2.1** (Low-Level drajveri). To će donijeti primjetno poboljšanje u preciznosti.
*   **Dugoročno i najbolje:** Ako je cilj apsolutna robusnost i najviša kvaliteta dimanja, implementirajte **Poboljšanje 2.2.2** (Hardverski-upravljan tajming). To je industrijski standard za ovakve aplikacije.