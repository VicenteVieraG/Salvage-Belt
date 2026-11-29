#pragma once

namespace salvage::visual {

enum class Screen { menu, rescue, sandbox };

/// Enter the native raylib event loop and release resources on exit.
int runGame(Screen startScreen);

}
