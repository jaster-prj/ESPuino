#include <Arduino.h>
#include "settings.h"

#include "Port.h"

#include "Log.h"

bool Port_Detect_Mode_HP(bool _state) {
#ifndef DETECT_HP_ON_HIGH
	return _state;
#else
	return !_state;
#endif
}

// GPIO-only implementation used when no port-expander backend is selected.
#if !defined(PE_PCA9555) && !defined(PE_MCP23017)
void Port_Init(void) {
}

void Port_Cyclic(void) {
}

bool Port_Read(const uint8_t _channel) {
	if (_channel <= MAX_GPIO) {
		return digitalRead(_channel);
	}
	return true;
}

void Port_Write(const uint8_t _channel, const bool _newState, const bool _initGpio) {
	if (_channel > MAX_GPIO) {
		return;
	}
	#ifdef GPIO_PA_EN
	if (_channel == GPIO_PA_EN) {
		Log_Println(_newState ? paOn : paOff, LOGLEVEL_NOTICE);
	}
	#endif
	#ifdef GPIO_HP_EN
	if (_channel == GPIO_HP_EN) {
		Log_Println(_newState ? hpOn : hpOff, LOGLEVEL_NOTICE);
	}
	#endif
	if (_initGpio) {
		pinMode(_channel, OUTPUT);
	}
	digitalWrite(_channel, _newState);
}

void Port_Write(const uint8_t _channel, const bool _newState) {
	Port_Write(_channel, _newState, false);
}

void Port_Exit(void) {
}
#endif
