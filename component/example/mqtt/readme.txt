##################################################################################
#                                                                                #
#                             Example MQTT                                       #
#                                                                                #
##################################################################################

Date: 2026-10-02

Table of Contents
~~~~~~~~~~~~~~~~~
 - Description
 - Setup Guide
 - Test Guide
 - Result description
 - Other Reference
 - Supported List

 
Description
~~~~~~~~~~~
        This is an example to use the MQTT APIs in example_mqtt.c. 
	
Setup Guide
~~~~~~~~~~~
1.To manage connection exception, LWIP_TCP_KEEPALIVE and LWIP_UART_ADAPTER in 
	   lwipopts.h must be enabled as follows.
[lwipopts.h]
	    #define LWIP_TCP_KEEPALIVE 1
	    #define LWIP_UART_ADAPTER 1

2.Build the mqtt example and flash firmware to the device:
	cd project/realtek_amebapro2_v0_example/GCC-RELEASE
	mkdir build
	cd build
	cmake .. -G"Unix Makefiles" -DCMAKE_TOOLCHAIN_FILE=../toolchain.cmake -DEXAMPLE=mqtt
	cmake --build . --target flash -j4

3.Connect the device to an AP by AT commands after boot:
	ATW0=<ssid>
	ATW1=<password>
	ATWC

4.Configure MQTT parameters by AT commands after boot, MQTT connection starts when all
  parameters are set:
	MQTTCLIENT=<client_id>
	MQTTUSER=<username>
	MQTTPASS=<password>
	MQTTADDR=<broker_address>
	MQTTPUB=<publish_topic>
	MQTTSUB=<subscribe_topic>
	MQTTSTART          check if all parameters are set
	MQTTSTATUS         show current configuration and connection status
  Alternatively, fill in the default values of mqtt_config in example_mqtt.c. If all
  parameters are set there, "Using pre-configured settings" is printed at boot and MQTT
  connection starts automatically after Wi-Fi is connected. AT commands above can still
  be used to change them at runtime.

5.(Optional) AT command over MQTT: messages received on subscribe topic are executed as
  AT commands, and the console output is published to publish topic.
  It is disabled by default, enable it when configuring cmake:
	cmake .. -G"Unix Makefiles" -DCMAKE_TOOLCHAIN_FILE=../toolchain.cmake -DEXAMPLE=mqtt -DUSE_ATCMD_MQTT=ON
  The option is cached in CMakeCache.txt, use -DUSE_ATCMD_MQTT=OFF or a clean build folder
  to disable it again.
  The output of a command is collected until no more output arrives (2 s before the first
  output, then 250 ms, or 2 s for ATWI), or a time limit is reached: 12 s for ATWI (ping),
  5 s for other commands. Output after that is not published, e.g. use ATWI=<host>,-n,10.
  An AT command (the received message) longer than LOG_SERVICE_BUFLEN - 1 characters is
  rejected, LOG_SERVICE_BUFLEN is 100 in platform_opts.h.

Test Guide
~~~~~~~~~~
The MQTT client connects to broker port 1883, and all parameters in Setup Guide step 4
(including username and password) must be set. Use either a local broker or a public broker.
Commands below use mosquitto clients (mosquitto_sub / mosquitto_pub) on PC.

A. Local broker
	Note: when AT command over MQTT is enabled, any client that can publish to the
	subscribe topic can run AT commands on the device. Use a local broker for this test.

	1) Install Mosquitto on a PC in the same LAN as the device.

	2) Mosquitto 2.x only listens on localhost and rejects anonymous clients by default.
	   Create mosquitto.conf:
		listener 1883 0.0.0.0
		allow_anonymous false
		password_file <path>/passwd

	3) Create user and start broker, allow port 1883 in firewall:
		mosquitto_passwd -c <path>/passwd mqtt
		mosquitto -c mosquitto.conf -v
	   On Windows, the installer may also install a mosquitto service running with the
	   default config on 127.0.0.1:1883. Stop it by "net stop mosquitto" (as administrator),
	   or use the PC IP instead of 127.0.0.1 in the commands below.

	4) Configure device by AT commands:
		MQTTCLIENT=pro2_mqtt
		MQTTUSER=mqtt
		MQTTPASS=<password>
		MQTTADDR=<PC IP>
		MQTTPUB=pro2/mqtt/res
		MQTTSUB=pro2/mqtt/req

	5) On PC, monitor topics and publish a message:
		mosquitto_sub -h <PC IP> -u mqtt -P <password> -t "pro2/mqtt/#" -v
		mosquitto_pub -h <PC IP> -u mqtt -P <password> -t pro2/mqtt/req -m "hello"
	   When AT command over MQTT is enabled, publish an AT command instead:
		mosquitto_pub -h <PC IP> -u mqtt -P <password> -t pro2/mqtt/req -m "ATW?"

B. Public broker (broker.emqx.io)
	No broker setup is needed, the device must be able to access internet.
	broker.emqx.io accepts any username and password on port 1883.
	Use a unique topic name since the broker is shared by everyone.
	Note: anyone on the public broker can publish to your subscribe topic and read the publish topic.

	1) Configure device by AT commands:
		MQTTCLIENT=<unique client id>
		MQTTUSER=test
		MQTTPASS=test
		MQTTADDR=broker.emqx.io
		MQTTPUB=<unique prefix>/res
		MQTTSUB=<unique prefix>/req

	2) On PC, monitor topics and publish a message:
		mosquitto_sub -h broker.emqx.io -t "<unique prefix>/#" -v
		mosquitto_pub -h broker.emqx.io -t <unique prefix>/req -m "hello"

Expected result
	1) MQTTSTATUS shows "MQTT Status: Connected".
	2) Device log prints "Message arrived on topic ..." with the published message.
	3) AT command over MQTT disabled: "hello from AMEBA <count>" is received on the publish
	   topic every 5 seconds.
	4) AT command over MQTT enabled: no periodic message. The AT command output (e.g. ATW?)
	   is received on the publish topic, or "ERROR: No response" if no output is captured.
	
Result description
~~~~~~~~~~~~~~~~~~
	In the example, MQTT task is created to present MQTT connection and message processing, including:
	    1) Check WIFI status and wait WIFI to be connected. MQTT will start after device connected 
	       with AP and got IP.
	    2) Establish TCP/IP connection with MQTT server.
	    3) Send a CONNECT message to server and wait for a CONNACK message from server.
	    4) Subscribe to a topic, sending SUBSCRIBE to server and wait for SUBACK from server.
	    5) Publish message "hello from AMEBA <count>" to publish topic every 5 seconds
	       (only when AT command over MQTT is disabled).
	    6) Read and response message. Keep alive with server.
	    7) If mqtt status is set to MQTT_START, the client will close the TCP/IP socket connection, and
	       restart the session by opening a new socket to the server and issuing a CONNECT message.
	       The client will subscribe to the topic again.

Other Reference
~~~~~~~~~~~~~~~
        For more details, please refer to UM0060 Realtek Ameba-all MQTT User Guide.pdf

Supported List
~~~~~~~~~~~~~~
[Supported List]
        Supported :
          RTL8735B