### Test_ros
O test_ros.cpp é o primeiro test do controle juntando freertos, microros e quartenions. 
Usei xTaskCreatePinnedToCore com esses argumentos porque no ESP32 (dual-core Xtensa LX6/LX7) o FreeRTOS tem uma particularidade que o xTaskCreate comum não controla: em qual núcleo a task vai rodar.

Para um controlador de atitude que vai conviver com micro-ROS / serial / Wi-Fi, cada parâmetro ali é uma decisão de isolamento:

    Fixar no Core 1 (1): no ESP32 clássico, o stack de Wi-Fi/TCP-IP e partes da cola do Arduino/sistema costumam rodar no Core 0 (PRO CPU). Fixar o controle no Core 1 (APP CPU) reduz a chance de uma interrupção ou pico de rede empurrar o dt da malha — embora o micro-ROS em si também possa competir por CPU/barramento se ambos estiverem no mesmo core.

    Prioridade 4: no FreeRTOS, o escalonador sempre escolhe a task pronta de maior prioridade. Se a task do micro-ROS (serialização, transporte, rclc_executor_spin_some) estiver em prioridade menor (ex.: 2 ou 3), ela não preempta o controle no meio do cálculo. Cuidado: se a prioridade ficar alta demais (acima de timers/watchdog internos ou tarefas críticas do sistema), você pode causar starvation ou TWDT reset.

    Stack 4096 (palavras no ESP-IDF/FreeRTOS, não bytes): o tamanho da pilha precisa aguentar o frame da função, variáveis locais (ImuSample, Quat, Euler), chamadas de math.h e formatação de log. Se estourar, dá stack overflow e reinicia o chip.

    Handle nullptr: como eu não ia suspender, deletar nem monitorar essa task de fora no exemplo mínimo, não precisei guardar TaskHandle_t.

    Quando isso não é a escolha ideal

    Sem necessidade de fixar núcleo: xTaskCreate (com tskNO_AFFINITY) deixa o escalonador balancear; em sistemas simples, fixar na mão às vezes deixa um núcleo ocioso enquanto o outro satura.

    Acesso compartilhado a barramento (ex.: Wire / I2C ou SPI): fixar em cores diferentes não resolve contenção de hardware. Se o controle lê a IMU no Core 1 e outra task mexe no mesmo barramento no Core 0, você ainda precisa de sincronização/mutex ou concentrar o I2C em um único dono.

    Latência sub-milissegundo / jitter rígido: vTaskDelayUntil depende do tick do RTOS (geralmente 1 ms). Para taxas mais altas ou mais determinísticas, hardware timer + notificação/interrupção costuma ser mais previsível que só ajustar prioridade e core.