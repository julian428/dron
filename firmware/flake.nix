{
  description = "Środowisko deweloperskie dla drona na STM32F411";

  inputs = {
    nixpkgs.url = "github:NixOS/nixpkgs/nixos-unstable";
    flake-utils.url = "github:numtide/flake-utils";
  };

  outputs = { self, nixpkgs, flake-utils }:
    flake-utils.lib.eachDefaultSystem (system:
      let
        pkgs = import nixpkgs {
          inherit system;
          config.allowUnfree = true;
        };
      in
      {
        devShells.default = pkgs.mkShell {
          buildInputs = with pkgs; [
            # Kompilator i narzędzia budowania
            gcc-arm-embedded
            gnumake
            
            # Programowanie i debugowanie
            stlink
            openocd
            
            # Narzędzia pomocnicze
            screen # Do podglądu UART
            minicom
          ];

          shellHook = ''
            echo "--- Środowisko deweloperskie drona aktywne ---"
            echo "MCU: STM32F411CEU6 | Kompilator: arm-none-eabi-gcc"
            echo "Dostępne narzędzia: make, st-flash, openocd"
            echo "Komenda do Flashowania projektu na STM:"
            echo "st-flash write build/Dron.bin 0x08000000"
          '';
        };
      });
}
