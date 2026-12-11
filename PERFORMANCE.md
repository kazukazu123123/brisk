# インタプリタ高速化の測定と検証

測定日 2026-12-11 JST。基準コミットは `41c32a6af69dce18b92f96ec8217d39a97666bd4`。最終測定対象のコードは `5128e9b`、作業ブランチは `perf/interpreter`。

## 環境と測定方法

- Debian 13、Linux 6.18.64、x86-64、AMD EPYC 9V74（仮想環境）。比較では同じ実行環境と論理CPU 2を使用した。
- Rust 1.100.1（`20ddd01716a87c0fcf06ae4752d85a4abc15bcdf`）、LLVM 23.1.5。既定のreleaseビルドは両コミットとも `opt-level=3`。CPU固有のコンパイル設定を追加していない。
- 初期版と最終版を交互に実行し、各7回の中央値を採用した。既存の `examples/bench.rs` は各2億ゲスト命令。追加ベンチマークは各3,000万ゲスト命令。同じ追加ベンチマークを基準コミットでもコンパイルした。
- ケースごとに新しいHartとRAMを用意し、ベンチマーク本体の `Hart::run` を `Instant` で計測した。キャッシュが空の状態から実行し、準備とCRCの照合は計測区間外。追加ケースは実行予算を使い切ったことと途中終了がなかったことを検査する。
- MIPSは実行したゲスト命令数を実時間で割った値。回ごとのばらつきは特に短時間のケースやVMの負荷で変わる。表に中央値と最小・最大を載せた。

## 同一環境での変更前後

### 既存の2億命令ベンチマーク

| ワークロード | 初期 MIPS［範囲］ | 最適化後 MIPS［範囲］ | 比率 |
|---|---:|---:|---:|
| compute | 247.58 ［242.89–256.32］ | 1,215.31 ［866.31–1,366.53］ | 4.91× |
| ram-load | 187.41 ［171.60–197.42］ | 356.97 ［244.25–384.99］ | 1.90× |
| ram-store | 144.86 ［142.03–154.42］ | 345.49 ［253.89–362.43］ | 2.38× |
| mul | 236.77 ［204.80–239.96］ | 1,267.75 ［824.70–1,361.11］ | 5.35× |
| block4 | 276.87 ［270.11–287.89］ | 938.19 ［726.18–967.15］ | 3.39× |
| rv32-compute | 228.88 ［212.88–245.73］ | 1,247.82 ［762.42–1,406.76］ | 5.45× |
| rv32-ram-load | 165.21 ［158.01–170.34］ | 425.36 ［384.87–435.36］ | 2.57× |

### 追加の3,000万命令ベンチマーク

| ワークロード | 初期 MIPS［範囲］ | 最適化後 MIPS［範囲］ | 比率 |
|---|---:|---:|---:|
| long-block | 297.19 ［237.49–315.02］ | 879.29 ［681.31–886.81］ | 2.96× |
| block-transitions | 224.60 ［204.27–237.75］ | 1,330.07 ［907.10–1,608.09］ | 5.92× |
| conditional | 227.40 ［207.20–234.95］ | 226.43 ［217.32–245.02］ | 1.00× |
| indirect | 199.72 ［192.61–207.28］ | 226.35 ［171.53–237.55］ | 1.13× |
| load-store | 179.15 ［148.66–184.50］ | 361.31 ［351.46–392.55］ | 2.02× |
| working-set-8m | 186.99 ［103.18–200.26］ | 372.32 ［345.01–386.18］ | 1.99× |
| block-cache-conflict | 15.09 ［13.78–16.40］ | 1,591.10 ［1,395.47–1,628.50］ | 105.44× |
| block-cache-miss | 14.91 ［14.65–16.02］ | 23.70 ［21.77–24.95］ | 1.59× |
| sv32-tlb-hit | 64.39 ［59.32–66.85］ | 102.55 ［92.34–108.05］ | 1.59× |
| sv32-tlb-miss | 40.70 ［39.29–42.82］ | 62.77 ［51.26–66.64］ | 1.54× |
| sv39-tlb-hit | 66.55 ［59.60–68.56］ | 99.84 ［93.77–106.90］ | 1.50× |
| sv39-tlb-miss | 29.43 ［27.10–30.60］ | 56.92 ［51.68–59.52］ | 1.93× |
| pmp | 87.22 ［76.21–92.58］ | 135.79 ［120.79–145.90］ | 1.56× |
| compressed | 278.54 ［256.81–294.27］ | 1,109.11 ［1,057.65–1,171.20］ | 3.98× |
| atomic | 128.03 ［124.82–133.71］ | 144.47 ［140.67–157.71］ | 1.13× |
| softfloat | 39.90 ［36.73–42.23］ | 40.05 ［39.11–42.87］ | 1.00× |
| self-modifying | 14.38 ［13.10–14.95］ | 20.93 ［20.17–21.52］ | 1.46× |
| xorshift-checksum | 208.91 ［182.44–223.24］ | 394.03 ［279.71–402.54］ | 1.89× |
| crc32 | 196.16 ［181.30–217.98］ | 369.90 ［239.12–384.95］ | 1.89× |

`block-transitions` は16ブロックの周回。`block-cache-conflict` は初期版で同じスロットを奪い合う16ブロック。`block-cache-miss` は両版の8,192スロットを超える16,384ブロックの周回。両Svモードのミスケースは、同じTLBスロットを奪い合う2ページを交互に参照する。CRC-32は64 KiBに対するIEEE CRC-32をゲストが表引きで計算し、ホストのビット単位の計算結果で検証する。CoreMarkのスコアは計測していない。

## 実装と変更単位の測定

整数レジスタ命令を8バイトの内部表現に変換し、直接・間接・条件分岐をブロック末尾で処理する。公開の `decode::Inst` と `decode::Decoded` は維持した。単一ブロックの自己ループと、キャッシュ済みの直接ジャンプで閉じる短い周回では、切りのよい回数分をまとめて実行する。周回に含める命令は整数レジスタだけに作用する。リンクを書き込むジャンプ、途中予算、RV32のアドレス折り返しも元の命令単位の結果を保つ。複数ブロックの探索は最大32ブロック・128ゲスト命令で、残り予算512命令以上のとき256命令に1回まで。制御移動も予算に含め、端数は通常のブロック実行で処理する。

キャッシュは実行中もスロットにブロックを保持し、短い本体をインラインで格納する。PCの上位ビットをスロット計算に取り込み、一定間隔に配置されたコードの衝突を減らした。フェッチ時に物理コードページを記録し、コード書き込みや `FENCE.I`、`SFENCE.VMA`、`satp`・PMPへのCSR書き込みは世代を更新する。自己リンクは世代を再確認する。複数ブロックを連結する際は、各ブロックのPC、権限、`satp`、世代を照合する。キャッシュを実行呼び出しの間だけローカルで所有し、ホストのBusがパニックした後に実行を再開する場合は新しいキャッシュを用意する。

Mモードの制限なし整数ロード・ストアでは、ブロック内で権限条件を共有し、幅ごとのlittle-endianアクセスを使う。RAMフックはアクセスのたびに呼ぶ。ミスアライン、範囲外とMMIO、ページ変換が必要なアクセスは従来のアクセス経路に入る。TLBヒット時は解決済みの4 KiB物理ページとPTEフラグを再利用し、アクセス時のSUM・MXR・A/DとPMP判定を維持する。SoftFloatは実行器内の処理分岐をインライン化し、演算・丸め・例外フラグの実装を維持した。

以下は開発中の段階測定。Linux CPU 2を使用し、基準5回・各段階3回の中央値を比較した。追加ケースの予算はこの段階では1,000万命令。XLENの比較はCPU 3で候補と対照を5回ずつ交互に測定した。小さい差は実行順やバイナリ配置の影響も受ける。

| コミット | 変更 | 段階の観測値（MIPS、前 → 後） |
|---|---|---|
| `030dc47` | 予算をブロック単位に集約、キャッシュの取り出しを削減 | compute 280.9 → 240.6, block-transitions 228.1 → 240.7 |
| `7c25950` | RAMの固定幅読み書き | rv32-ram-load 179.6 → 219.7 |
| `229a324` | 同じブロックを再照合せず再利用 | compute 250.8 → 379.0 |
| `0810ba8` | 制御移動をブロック末尾へ分離 | compute 379.0 → 310.7, compressed 338.7 → 385.9 |
| `775946c` | 整数命令を8バイトの内部表現で実行 | block4 332.6 → 438.8, xorshift-checksum 258.1 → 325.4 |
| `8a5c593` | PMPの先頭領域と4バイト単位の判定 | pmp 98.3 → 142.2, sv39-tlb-miss 29.9 → 53.6 |
| `24d88af` | TLBに解決済みの物理ページを記録 | sv39-tlb-hit 94.0 → 99.0 |
| `9be6056` | 短いブロックをインライン化、PC上位を混合 | block-cache-conflict 16.6 → 254.0 |
| `0675c57` | レジスタのみの自己ループをまとめて実行 | compute 486.0 → 1,226.7, block4 481.3 → 1,011.7 |
| `9afb383` | ロード・ストアの幅別実行と権限の共有 | ram-store 201.9 → 372.2, load-store 267.1 → 369.9 |
| `02b1165` | 割り込み判定を状態変更時に限定、物理フェッチを短縮 | self-modifying 17.4 → 22.6 |
| `1d92da3` | 連結中のPC書き込みを省略 | ram-load 413.1 → 431.6 |
| `2bbc95c` | 浮動小数点・Atomicの実行器に直接分岐 | softfloat 36.8 → 39.1, atomic 140.8 → 149.0 |
| `c685fac` | 整数ブロックの閉じた周回を連結 | block-transitions 172.3 → 1,566.3, block-cache-conflict 235.3 → 1,595.7 |
| `93f889f` | RV32/RV64の実行ループ特殊化 | ram-load 350.7 → 397.6, ram-store 299.5 → 354.7, rv32-ram-load 349.6 → 413.6, indirect 189.4 → 229.5 |
| `5128e9b` | 浮動小数点命令の分岐処理を実行器内へインライン化 | softfloat 37.4 → 41.9 |

`9be6056` の衝突ケースは当時 `block-cache-miss` という名前だった。現在の容量超過ケースとは別の測定。予算処理・末尾分離は単独では一部の短いループが低下し、後続の内部表現・連結と組み合わせて改善した。TLBの記録方式だけを変えた場合、ヒット時の差は小さかった。FPの行はCPU 4、1,500万命令、7回の交互測定。

Linux x86-64での `size_of::<Hart>()` は4,104 Bから2,552 Bに減少した（ヒープ上のキャッシュを除く）。既存ベンチ実行ファイルの `.text` は310,662 Bから325,798 Bへ増加した（+4.9%）。

### 比較したディスパッチ方式

CPU 3で5回ずつ交互に測定した。数値はMIPSの中央値。

| 指標 | enum・共通XLENループ | 関数ポインタ | enum・XLEN特殊化 |
|---|---:|---:|---:|
| compute | 1,431.44 | 1,164.91 | 1,279.49 |
| block4 | 745.21 | 620.06 | 717.90 |
| long-block | 870.28 | 491.55 | 857.75 |
| block-transitions | 1,554.98 | 1,144.50 | 1,522.27 |
| ram-load | 350.67 | 357.25 | 397.64 |
| ram-store | 299.47 | 291.99 | 354.71 |
| rv32-ram-load | 349.56 | 379.25 | 413.65 |
| indirect | 189.39 | 183.76 | 229.49 |

安定した整数命令だけを対象に、デコード済み処理を呼び出す関数ポインタを周回前に割り当てる方式も試した。間接呼び出しを使う方式は長い本体や複数ブロックの周回で低下したため、enumの分岐表を採用した。整数ブロック全体を別経路に分ける試作は、長い本体では伸びたが、短い混在ブロックとRAMアクセスが落ちたため撤回した。

### コンパイラ設定

CPU 3で候補ごとに3回測定した。追加ケースの予算は1,000万命令。相対値は全ケースを同じ重みで扱った、既定値に対する中央値の比率の幾何平均。

| 設定 | opt | LTO | CGU | 全体相対 | RAM store MIPS | Sv39 hit MIPS | SoftFloat MIPS | .text B |
|---|---:|---|---:|---:|---:|---:|---:|---:|
| default | 3 | なし | 16 | 1.000× | 313.12 | 106.39 | 38.17 | 326,118 |
| opt2 | 2 | なし | 16 | 0.987× | 300.87 | 108.34 | 32.89 | 321,990 |
| cgu1 | 3 | なし | 1 | 0.945× | 352.28 | 106.98 | 39.81 | 324,502 |
| thin | 3 | Thin | 16 | 1.019× | 322.38 | 109.49 | 33.02 | 324,326 |
| thin-cgu1 | 3 | Thin | 1 | 1.005× | 351.71 | 105.35 | 35.50 | 323,414 |
| fat | 3 | Fat | 16 | 1.017× | 305.32 | 111.40 | 41.74 | 309,270 |
| fat-cgu1 | 3 | Fat | 1 | 1.024× | 299.28 | 111.62 | 42.96 | 308,454 |
| pgo | 3 | なし | 16 | 1.044× | 339.71 | 150.69 | 54.46 | 336,086 |

コンパイラ設定の比較対象はFPインライン化直前の `93f889f`。PGOの学習には追加ケースの条件分岐、RAM混在、8 MiB、Sv39ヒット、Atomic、SoftFloat、xorshiftを使用した。既存の2億命令ベンチとCRC-32は学習対象から外した。PGOではSv39ヒットとSoftFloatが伸びた一方、CRC-32は432.63から349.85 MIPSに低下した。既定設定はランタイムや学習データに依存せず複数のケースで安定していたため維持した。表の `.text` はLinux向けの既存 `bench` 実行ファイルで測ったコードサイズで、ホスト単体の命令キャッシュミス数は測定していない。

## 正確性

- `cargo test` と `cargo test --release` は通常テスト98件すべて合格。既存91件を維持し、途中予算、リンクレジスタ、割り込みの境界、精密な例外PC、ページをまたぐ自己書き換え、PMPの4バイト境界、特権変更後のキャッシュ確認を追加した。
- `cargo fmt --check` と `cargo clippy --all-targets` は成功。Clippyの一意な警告8件はいずれも基準版にも存在する。
- `BRISK_FUZZ_SCALE=20 cargo test --release --test fuzz` は3件合格。
- QEMU linux-user 10.0.13とのRV32・RV64差分テストは成功。生成した命令列を実行し、32本の整数レジスタと512バイトのデータRAMを比較した。整数・圧縮命令・条件分岐・間接ジャンプ・メモリ・Atomicと一部の浮動小数点を含む。特権命令・MMU・PMPはbriskのテストで検証した。
- i686 Linux、AArch64 Linux、x86-64 Windows GNU向けの全ターゲットを `cargo check` で確認した。実機での実行・性能測定は上記Linux x86-64環境に限る。
- JIT、動的ネイティブコード生成、ホスト固有命令、外部crate、`unsafe` の追加はない。

### 基準版で再現した既存の仕様差

- C拡張を無効にした場合の命令アライメント。初期版で `Config::rv64i()` の `jal x0, +6` がPC 6の命令に到達した。仕様では `IALIGN=32` のジャンプ命令に対して命令アドレスミスアライン例外を上げる。今回の最適化は初期版の扱いを維持した。 [RISC-V ISA, RV32I Base Instruction Formats](https://docs.riscv.org/reference/isa/unpriv/rv32.html)
- PMPの部分一致。初期版で、上位4バイトだけに一致する優先NA4と下位を含むTORの両方が読み取りを許すと、整列済み8バイトロードが成功した。仕様では、最初に一致したPMPエントリがアクセス全体を包含する必要がある。今回の最適化はbyte単位で行っていた基準版の許可判定を、同等の4バイト単位にまとめた。 [RISC-V Privileged Architecture, PMP Priority and Matching Logic](https://docs.riscv.org/reference/isa/v20240411/_attachments/riscv-privileged.pdf#page=69)

## 残るコストと候補

- 初期版の生成アセンブリで各命令の予算判定とRAMの可変長コピーを確認した。最終版では予算をブロック境界へ移し、幅が確定したRAMアクセスを固定幅のロード・ストアに下げた。Debian環境には `perf` が用意されておらず、ハードウェアカウンターは取得していない。
- 条件分岐や間接ジャンプが多い場合は、分岐結果の計算、後続ブロックのタグ照合、ゲストPC更新が残る。動的な後続ブロックを世代付きで記憶する方法は、キャッシュ寿命と例外境界を保ちながら効果を測る余地がある。
- 真のキャッシュ容量ミスと自己書き換えでは再フェッチ・再デコード・ブロック割り当てが残る。コードページとスロットの逆引きによる部分無効化や、短いブロック用メモリの再利用が候補になる。
- Sv32/Sv39のTLBミスではページ表ウォーク、SoftFloatでは整数演算による正確な丸めが残る。PMPが複数領域にまたがる場合の優先順位判定と合わせ、整数自己ループのピークから離れる主なケース。

## 再現手順

リポジトリの最適化ブランチで以下を実行する。Windowsでは `cargo run --release --example bench` と `cargo run --release --example bench_workloads -- 30000000` で同じワークロードを実行できる。

```sh
git worktree add --detach ../brisk-base 41c32a6af69dce18b92f96ec8217d39a97666bd4
cp examples/bench_workloads.rs ../brisk-base/examples/
cargo build --release --examples
cargo build --release --examples --manifest-path ../brisk-base/Cargo.toml
brisk_logs="$(mktemp -d)"

for pass in 1 2 3 4 5 6 7; do
    if [ $((pass % 2)) -eq 1 ]; then
        order='initial optimized'
    else
        order='optimized initial'
    fi
    for tree in $order; do
        dir=target/release/examples
        if [ "$tree" = initial ]; then dir=../brisk-base/$dir; fi
        taskset -c 2 "$dir/bench" >> "$brisk_logs/$tree-bench.log"
        taskset -c 2 "$dir/bench_workloads" 30000000 >> "$brisk_logs/$tree-workloads.log"
    done
done
```

実際に利用できる論理CPU番号を `taskset` に指定する。ケース名ごとに2列目のMIPSを集計する。

```sh
python3 - "$brisk_logs/initial-bench.log" "$brisk_logs/optimized-bench.log" \
    "$brisk_logs/initial-workloads.log" "$brisk_logs/optimized-workloads.log" <<'PY'
from collections import defaultdict
from statistics import median
import sys

for path in sys.argv[1:]:
    cases = defaultdict(list)
    with open(path) as log:
        for line in log:
            name, value, unit, *_ = line.split()
            if unit == "MIPS":
                cases[name.rstrip(":")].append(float(value))
    print(path)
    for name, values in cases.items():
        print(f"{name:22} {median(values):8.2f}  [{min(values):.2f}, {max(values):.2f}]")
PY
```

コンパイラ設定を比較する場合、候補ごとに独立した `CARGO_TARGET_DIR` を与え、`CARGO_PROFILE_RELEASE_OPT_LEVEL`、`CARGO_PROFILE_RELEASE_LTO`、`CARGO_PROFILE_RELEASE_CODEGEN_UNITS` を表の値に設定してから同じコマンドでビルドする。PGOの計測では学習と測定のビルド先を分ける。

```sh
rustup component add llvm-tools
brisk_profiles="$(mktemp -d)"
CARGO_TARGET_DIR="$brisk_profiles/train" \
    RUSTFLAGS="-Cprofile-generate=$brisk_profiles/raw" \
    cargo build --release --example bench_workloads
"$brisk_profiles/train/release/examples/bench_workloads" 1000000 \
    conditional load-store working-set-8m sv39-tlb-hit atomic softfloat xorshift-checksum
brisk_host="$(rustc -Vv | sed -n 's/^host: //p')"
"$(rustc --print sysroot)/lib/rustlib/$brisk_host/bin/llvm-profdata" merge \
    -o "$brisk_profiles/brisk.profdata" "$brisk_profiles"/raw/*.profraw
CARGO_TARGET_DIR="$brisk_profiles/use" \
    RUSTFLAGS="-Cprofile-use=$brisk_profiles/brisk.profdata" \
    cargo build --release --examples

cargo test
cargo test --release
cargo fmt --check
cargo clippy --all-targets
BRISK_FUZZ_SCALE=20 cargo test --release --test fuzz
QEMU_RISCV32=qemu-riscv32 QEMU_RISCV64=qemu-riscv64 \
    cargo test --release --test reference -- --ignored
```
