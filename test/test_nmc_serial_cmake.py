from pathlib import Path
import subprocess
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]


class NmcSerialCmakeTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.include = self.root / 'nmc' / 'include'
        (self.include / 'nmc').mkdir(parents=True)
        (self.include / 'nmc' / 'driver.h').write_text(
            '#include <string>\n'
            'namespace nmc { class Nmc { public: Nmc(const std::string&); }; }\n'
        )
        self.nmc_lib = self.root / 'nmc' / 'lib' / 'libnewnmc.so'
        self.nmc_lib.parent.mkdir(parents=True)
        self.serial_dir = self.root / 'serial' / 'build'
        self.serial_dir.mkdir(parents=True)
        self.source = self.root / 'project'
        self.source.mkdir()
        (self.source / 'CMakeLists.txt').write_text(
            'cmake_minimum_required(VERSION 3.10)\n'
            'project(nmc_link_test LANGUAGES CXX)\n'
            f'set(NMC_INCLUDE_DIR "{self.include}")\n'
            f'include("{ROOT / "cmake" / "NmcSerial.cmake"}")\n'
            'add_library(zebra_zero SHARED zebra.cpp)\n'
            'target_include_directories(zebra_zero PRIVATE "${NMC_INCLUDE_DIR}")\n'
            f'target_link_libraries(zebra_zero PUBLIC "{self.nmc_lib}")\n'
            f'zebra_zero_link_nmc_serial(zebra_zero "{self.nmc_lib}")\n'
            'add_executable(test_hardware main.cpp)\n'
            'target_link_libraries(test_hardware PRIVATE zebra_zero)\n'
            f'zebra_zero_link_nmc_serial(test_hardware "{self.nmc_lib}")\n'
        )
        (self.source / 'zebra.cpp').write_text(
            '#include <nmc/driver.h>\n'
            'void use_nmc() { nmc::Nmc bus("/dev/null"); }\n'
        )
        (self.source / 'main.cpp').write_text(
            'void use_nmc(); int main() { use_nmc(); }\n'
        )

    def compile_nmc(self, adapter, serial_library=None):
        code = '#include <nmc/driver.h>\n'
        if adapter:
            code += (
                'namespace serial { class Serial { public: '
                'void setBaudrate(unsigned int); void close(); }; }\n'
                'nmc::Nmc::Nmc(const std::string&) { '
                'serial::Serial s; s.setBaudrate(9600); s.close(); }\n'
            )
        else:
            code += 'nmc::Nmc::Nmc(const std::string&) {}\n'
        source = self.root / 'nmc.cpp'
        source.write_text(code)
        command = ['c++', '-shared', '-fPIC', '-I', str(self.include), str(source)]
        if serial_library:
            command.extend([str(serial_library), f'-Wl,-rpath,{serial_library.parent}'])
        command.extend(['-o', str(self.nmc_lib)])
        subprocess.run(command, check=True, capture_output=True)

    def compile_serial(self, shared=True, complete=True):
        source = self.root / 'serial.cpp'
        source.write_text(
            'namespace serial { class Serial { public: '
            'void setBaudrate(unsigned int); void close(); }; }\n'
            'void serial::Serial::setBaudrate(unsigned int) {}\n'
            + ('void serial::Serial::close() {}\n' if complete else '')
        )
        if shared:
            library = self.serial_dir / 'libserial.so'
            command = ['c++', '-shared', '-fPIC', str(source), '-o', str(library)]
            subprocess.run(command, check=True, capture_output=True)
        else:
            library = self.serial_dir / 'libserial.a'
            obj = self.root / 'serial.o'
            subprocess.run(
                ['c++', '-c', '-fPIC', str(source), '-o', str(obj)],
                check=True, capture_output=True
            )
            subprocess.run(['ar', 'rcs', str(library), str(obj)],
                           check=True, capture_output=True)
        return library

    def configure(self, *args):
        return subprocess.run(
            ['cmake', '-S', str(self.source), '-B', str(self.root / 'build'), *args],
            text=True, capture_output=True
        )

    def build_and_run(self):
        subprocess.run(['cmake', '--build', str(self.root / 'build')],
                       check=True, capture_output=True)
        subprocess.run([str(self.root / 'build' / 'test_hardware')],
                       check=True, capture_output=True)

    def test_native_nmc_needs_no_serial(self):
        self.compile_nmc(adapter=False)
        result = self.configure()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.build_and_run()

    def test_adapter_finds_shared_serial_in_sibling_checkout(self):
        self.compile_nmc(adapter=True)
        self.compile_serial()
        result = self.configure()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.build_and_run()

    def test_adapter_finds_serial_next_to_nmc(self):
        self.compile_nmc(adapter=True)
        library = self.compile_serial()
        library.rename(self.nmc_lib.parent / library.name)
        result = self.configure()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.build_and_run()

    def test_adapter_links_explicit_static_serial(self):
        self.compile_nmc(adapter=True)
        library = self.compile_serial(shared=False)
        result = self.configure(f'-DNMC_SERIAL_LIBRARY={library}')
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.build_and_run()

    def test_adapter_with_recorded_serial_dependency(self):
        library = self.compile_serial()
        self.compile_nmc(adapter=True, serial_library=library)
        result = self.configure()
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.build_and_run()

    def test_adapter_without_serial_fails_at_configure(self):
        self.compile_nmc(adapter=True)
        result = self.configure()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('NMC_LIBRARY cannot be linked', result.stderr)
        self.assertIn('NMC_SERIAL_LIBRARY', result.stderr)

    def test_adapter_without_compatible_serial_fails_at_configure(self):
        self.compile_nmc(adapter=True)
        self.compile_serial(complete=False)
        result = self.configure()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('NMC_LIBRARY cannot be linked', result.stderr)
        self.assertIn('NMC_SERIAL_LIBRARY', result.stderr)

    def test_explicit_incomplete_serial_fails_at_configure(self):
        self.compile_nmc(adapter=True)
        library = self.compile_serial(complete=False)
        result = self.configure(f'-DNMC_SERIAL_LIBRARY={library}')
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('NMC_LIBRARY cannot be linked with NMC_SERIAL_LIBRARY', result.stderr)


if __name__ == '__main__':
    unittest.main()
