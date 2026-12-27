import os

def main():
    autons_dir = "autons"
    if not os.path.exists(autons_dir):
        print("Directory " + autons_dir + " not found.")
        return

    assets = []
    # Recursively find all files in the autons directory
    for root, _, files in os.walk(autons_dir):
        for file in files:
            filepath = os.path.join(root, file)
            filepath_posix = filepath.replace('\\', '/')
            symbol_base = filepath_posix.replace('/', '_').replace('.', '_').replace('-', '_')
            assets.append((filepath_posix, symbol_base))

    with open("include/app/auton_assets.hpp", "w") as f:
        f.write("#pragma once\n")
        f.write("#include <unordered_map>\n")
        f.write("#include <string>\n")
        f.write("#include <cstdint>\n")
        f.write("#include \"lemlib/asset.hpp\"\n\n")
        f.write("namespace app {\n")
        f.write("    extern std::unordered_map<std::string, asset> auton_assets;\n")
        f.write("}\n")

    with open("src/app/auton_assets.cpp", "w") as f:
        f.write("#include \"app/auton_assets.hpp\"\n\n")
        f.write("extern \"C\" {\n")
        for filepath, symbol in assets:
            f.write("    extern uint8_t _binary_%s_start[];\n" % symbol)
            f.write("    extern uint8_t _binary_%s_size[];\n" % symbol)
        f.write("}\n\n")
        
        f.write("namespace app {\n")
        f.write("std::unordered_map<std::string, asset> auton_assets = {\n")
        for filepath, symbol in assets:
            key = filepath.replace("autons/", "", 1)
            f.write("    {\"%s\", {_binary_%s_start, (size_t)_binary_%s_size}},\n" % (key, symbol, symbol))
        f.write("};\n")
        f.write("}\n")

    print("Generated src/app/auton_assets.cpp and include/app/auton_assets.hpp successfully.")

if __name__ == "__main__":
    main()
