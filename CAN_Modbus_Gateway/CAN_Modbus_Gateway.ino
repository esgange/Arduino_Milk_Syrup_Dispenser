#include "Gateway.h"

gw::Gateway gateway;
void setup() { gateway.begin(); }
void loop() { gateway.service(); }
