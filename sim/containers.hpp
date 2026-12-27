// Small containers used by the simulator: fixed vector, sorted flat map and flat set.

#pragma once
#include <algorithm>
#include <atomic>
#include <cstring>
#include <memory>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>
#include <vector>

namespace ap::sim {

    // Intrusive 8-byte ref-counted pointer with cache-line-isolated refcount header and bounded TLS recycling.
    struct alignas(64) RefHdr {
        mutable std::atomic<uint32_t> refs{1};
        bool immortal = false;
        RefHdr() = default;
        RefHdr(RefHdr const&) noexcept {}
        RefHdr& operator=(RefHdr const&) noexcept { return *this; }
    };

    template <typename T, size_t Cap>
    struct RecycleBin {
        std::vector<T*> items;
        // outside the object: GCC drops a store to a member in the destructor, and frees can still arrive after it
        static inline thread_local bool alive = true;
        RecycleBin() { items.reserve(std::min<size_t>(Cap, 64)); }
        ~RecycleBin() {
            alive = false;
            for (T* p : items) delete p;
            items.clear();
        }
        void trim(size_t keep = 32) {
            while (items.size() > keep) {
                delete items.back();
                items.pop_back();
            }
        }
    };

    template <typename T, size_t GlobalCap>
    struct SpillPool {
        std::atomic_flag lock = ATOMIC_FLAG_INIT;
        T* items[GlobalCap]{};
        size_t n = 0;
        bool alive = true;
        ~SpillPool() {
            while (lock.test_and_set(std::memory_order_acquire)) {}
            alive = false;
            for (size_t i = 0; i < n; ++i) delete items[i];
            n = 0;
            lock.clear(std::memory_order_release);
        }
        size_t popBatch(std::vector<T*>& dst, size_t want) noexcept {
            if (lock.test_and_set(std::memory_order_acquire)) return 0;
            size_t got = 0;
            if (alive) {
                while (got < want && n > 0) {
                    dst.push_back(items[--n]);
                    ++got;
                }
            }
            lock.clear(std::memory_order_release);
            return got;
        }
        size_t pushBatch(std::vector<T*>& src, size_t give) noexcept {
            if (lock.test_and_set(std::memory_order_acquire)) return 0;
            size_t put = 0;
            if (alive) {
                while (put < give && n < GlobalCap && !src.empty()) {
                    items[n++] = src.back();
                    src.pop_back();
                    ++put;
                }
            }
            lock.clear(std::memory_order_release);
            return put;
        }
        void trim(size_t keep = 0) noexcept {
            while (lock.test_and_set(std::memory_order_acquire)) {}
            if (alive) {
                while (n > keep) delete items[--n];
            }
            lock.clear(std::memory_order_release);
        }
    };

    inline std::atomic<bool> g_spillEnabled{false};

    template <typename T>
    struct RefCapOf {
        static constexpr size_t value = 128;
    };
    template <typename T>
        requires requires { T::kRecycleCap; }
    struct RefCapOf<T> {
        static constexpr size_t value = T::kRecycleCap;
    };

    template <typename T>
    struct RefTraits {
        static constexpr size_t kCap = RefCapOf<T>::value;
        static constexpr size_t kBatch = 16;
        static constexpr size_t kGlobalCap = kCap * 2;
        static SpillPool<T, kGlobalCap>& spill() {
            static SpillPool<T, kGlobalCap> p;
            return p;
        }
        static RecycleBin<T, kCap>& bin() {
            thread_local RecycleBin<T, kCap> b;
            return b;
        }
        static T* allocNew() {
            auto& b = bin();
            if (b.alive && b.items.empty() && g_spillEnabled.load(std::memory_order_relaxed))
                spill().popBatch(b.items, kBatch);
            if (b.alive && !b.items.empty()) {
                T* p = b.items.back();
                b.items.pop_back();
                p->resetForCreate();
                p->refs.store(1, std::memory_order_relaxed);
                return p;
            }
            return new T();
        }
        static T* allocClone(T const& o) {
            auto& b = bin();
            if (b.alive && b.items.empty() && g_spillEnabled.load(std::memory_order_relaxed))
                spill().popBatch(b.items, kBatch);
            if (b.alive && !b.items.empty()) {
                T* p = b.items.back();
                b.items.pop_back();
                p->assignClone(o);
                p->refs.store(1, std::memory_order_relaxed);
                return p;
            }
            return new T(o);
        }
        static void destroy(T* p) noexcept {
            if (p->immortal) return;
            p->onRecycle();
            auto& b = bin();
            if (b.alive && !p->oversized()) {
                if (b.items.size() >= kCap && g_spillEnabled.load(std::memory_order_relaxed))
                    spill().pushBatch(b.items, kBatch);
                if (b.items.size() < kCap) {
                    b.items.push_back(p);
                    return;
                }
            }
            delete p;
        }
        static void trimEpoch(size_t keep = 32) noexcept {
            bin().trim(keep);
            spill().trim(0);
        }
    };

    template <typename T>
    class RefPtr {
    public:
        RefPtr() noexcept = default;
        RefPtr(std::nullptr_t) noexcept {}
        RefPtr(RefPtr const& o) noexcept : m_p(o.m_p) {
            if (m_p) m_p->refs.fetch_add(1, std::memory_order_relaxed);
        }
        RefPtr(RefPtr&& o) noexcept : m_p(o.m_p) { o.m_p = nullptr; }
        ~RefPtr() noexcept { reset(); }

        RefPtr& operator=(RefPtr const& o) noexcept {
            if (m_p != o.m_p) {
                T* old = m_p;
                m_p = o.m_p;
                if (m_p) m_p->refs.fetch_add(1, std::memory_order_relaxed);
                if (old && old->refs.fetch_sub(1, std::memory_order_acq_rel) == 1) RefTraits<T>::destroy(old);
            }
            return *this;
        }
        RefPtr& operator=(RefPtr&& o) noexcept {
            if (this != &o) {
                T* old = m_p;
                m_p = o.m_p;
                o.m_p = nullptr;
                if (old && old->refs.fetch_sub(1, std::memory_order_acq_rel) == 1) RefTraits<T>::destroy(old);
            }
            return *this;
        }
        RefPtr& operator=(std::nullptr_t) noexcept {
            reset();
            return *this;
        }

        void reset() noexcept {
            if (m_p) {
                T* old = m_p;
                m_p = nullptr;
                if (old->refs.fetch_sub(1, std::memory_order_acq_rel) == 1) RefTraits<T>::destroy(old);
            }
        }
        void swap(RefPtr& o) noexcept { std::swap(m_p, o.m_p); }
        T* get() const noexcept { return m_p; }
        T& operator*() const noexcept { return *m_p; }
        T* operator->() const noexcept { return m_p; }
        explicit operator bool() const noexcept { return m_p != nullptr; }
        long use_count() const noexcept { return m_p ? static_cast<long>(m_p->refs.load(std::memory_order_acquire)) : 0; }

        friend bool operator==(RefPtr const& a, RefPtr const& b) noexcept { return a.m_p == b.m_p; }
        friend bool operator!=(RefPtr const& a, RefPtr const& b) noexcept { return a.m_p != b.m_p; }
        friend bool operator==(RefPtr const& a, std::nullptr_t) noexcept { return a.m_p == nullptr; }
        friend bool operator!=(RefPtr const& a, std::nullptr_t) noexcept { return a.m_p != nullptr; }

        static RefPtr adopt(T* p) noexcept {
            RefPtr r;
            r.m_p = p;
            return r;
        }
        static RefPtr create() { return adopt(RefTraits<T>::allocNew()); }
        static RefPtr clone(T const& o) { return adopt(RefTraits<T>::allocClone(o)); }

    private:
        T* m_p = nullptr;
    };

    template <typename T, int N>
    struct SmallVec {
        T data[N]{};
        int n = 0;

        // number of items
        int size() const { return n; }
        // true if there is no item
        bool empty() const { return n == 0; }

        // removes every item, the free slots stay zeroed
        void clear() {
            for (int i = 0; i < n; ++i) data[i] = T{};
            n = 0;
        }

        // first item, for loops
        T* begin() { return data; }
        // end of the items, for loops
        T* end() { return data + n; }
        // first item, for loops (const)
        T const* begin() const { return data; }
        // end of the items, for loops (const)
        T const* end() const { return data + n; }
        // item at index i
        T& operator[](int i) { return data[i]; }
        // item at index i (const)
        T const& operator[](int i) const { return data[i]; }
        // last item
        T& back() { return data[n - 1]; }

        // adds an item at the end, ignored when full
        void push_back(T const& value) {
            if (n < N) data[n++] = value;
        }

        // true if the value is in the vector
        bool contains(T const& value) const {
            for (int i = 0; i < n; ++i)
                if (data[i] == value) return true;
            return false;
        }

        // adds value if missing, returns true if added
        bool insert(T const& value) {
            if (contains(value)) return false;
            push_back(value);
            return true;
        }

        // 1 if the value is in the vector, 0 otherwise (like std::set::count)
        size_t count(T const& value) const { return contains(value) ? 1 : 0; }

        // removes every copy of value, keeps the order
        void erase(T const& value) {
            int w = 0;
            for (int i = 0; i < n; ++i)
                if (!(data[i] == value)) data[w++] = data[i];
            for (int i = w; i < n; ++i) data[i] = T{};
            n = w;
        }

        // removes the item at i, keeps the order
        void eraseAt(int i) {
            for (int j = i; j + 1 < n; ++j) data[j] = data[j + 1];
            --n;
            data[n] = T{};
        }
    };

    // Small-buffer vector with heap overflow: zero heap allocs for size <= N, lossless beyond N.
    template <typename T, int N>
    struct FlexVec {
        int n = 0;
        int cap = N;
        T* heap = nullptr;
        T data[N]{};

        FlexVec() = default;

        FlexVec(FlexVec const& o) : n(o.n), cap(N), heap(nullptr) {
            if (n > 0) {
                if (o.heap) {
                    int const allocCap = std::max(n, N);
                    heap = new T[static_cast<size_t>(allocCap)];
                    cap = allocCap;
                    std::copy_n(o.heap, n, heap);
                } else {
                    std::copy_n(o.data, n, data);
                }
            }
        }

        FlexVec(FlexVec&& o) noexcept : n(o.n), cap(o.cap), heap(o.heap) {
            if (!o.heap && n > 0) std::copy_n(o.data, n, data);
            o.n = 0;
            o.cap = N;
            o.heap = nullptr;
        }

        FlexVec& operator=(FlexVec const& o) {
            if (this == &o) return *this;
            int const on = o.n;
            if (on == 0) {
                n = 0;
                return *this;
            }
            if (!o.heap) {
                if (heap && cap < on) {
                    delete[] heap;
                    heap = nullptr;
                    cap = N;
                    std::copy_n(o.data, on, data);
                } else if (heap) {
                    std::copy_n(o.data, on, heap);
                } else {
                    std::copy_n(o.data, on, data);
                }
                n = on;
                return *this;
            }
            if (!heap || cap < on) {
                delete[] heap;
                int const allocCap = std::max(on, N);
                heap = new T[static_cast<size_t>(allocCap)];
                cap = allocCap;
            }
            std::copy_n(o.heap, on, heap);
            n = on;
            return *this;
        }

        FlexVec& operator=(FlexVec&& o) noexcept {
            if (this == &o) return *this;
            delete[] heap;
            n = o.n;
            cap = o.cap;
            heap = o.heap;
            if (!o.heap && n > 0) std::copy_n(o.data, n, data);
            o.n = 0;
            o.cap = N;
            o.heap = nullptr;
            return *this;
        }

        ~FlexVec() { delete[] heap; }

        T* buf() { return heap ? heap : data; }
        T const* buf() const { return heap ? heap : data; }

        int size() const { return n; }
        bool empty() const { return n == 0; }
        void clear() { n = 0; }

        T* begin() { return buf(); }
        T* end() { return buf() + n; }
        T const* begin() const { return buf(); }
        T const* end() const { return buf() + n; }
        T& operator[](int i) { return buf()[i]; }
        T const& operator[](int i) const { return buf()[i]; }
        T& back() { return buf()[n - 1]; }
        T const& back() const { return buf()[n - 1]; }

        void grow() {
            int const newCap = cap < 16 ? 16 : cap * 2;
            T* next = new T[static_cast<size_t>(newCap)];
            std::copy_n(buf(), n, next);
            delete[] heap;
            heap = next;
            cap = newCap;
        }

        void push_back(T const& value) {
            if (n >= cap) grow();
            buf()[n++] = value;
        }

        bool contains(T const& value) const {
            T const* p = buf();
            for (int i = 0; i < n; ++i)
                if (p[i] == value) return true;
            return false;
        }

        bool insert(T const& value) {
            if (contains(value)) return false;
            push_back(value);
            return true;
        }

        size_t count(T const& value) const { return contains(value) ? 1 : 0; }

        void erase(T const& value) {
            T* p = buf();
            int w = 0;
            for (int i = 0; i < n; ++i)
                if (!(p[i] == value)) p[w++] = p[i];
            n = w;
        }

        void eraseAt(int i) {
            T* p = buf();
            for (int j = i; j + 1 < n; ++j) p[j] = p[j + 1];
            --n;
        }
    };

    template <typename K, typename V, int BW = 1>
    struct FlatMap {
        std::vector<std::pair<K, V>> items;

        struct Bloom {
            uint64_t w[BW] = {};

            // true if the hash may be in the map
            bool test(uint64_t hash) const { return (w[(hash >> 6) % BW] >> (hash & 63)) & 1u; }
            // marks the hash as present
            void set(uint64_t hash) { w[(hash >> 6) % BW] |= 1ull << (hash & 63); }

            // forgets every hash
            void clear() {
                for (auto& x : w) x = 0;
            }
        } bloom;

        // key as 64 bits, int keys or (int, int) pairs
        static uint64_t keyBits(K const& key) {
            if constexpr (std::is_integral_v<K>)
                return static_cast<uint64_t>(static_cast<int64_t>(key));
            else
                return (static_cast<uint64_t>(static_cast<uint32_t>(key.first)) << 32) ^ static_cast<uint64_t>(static_cast<uint32_t>(key.second));
        }

        // fibonacci hashing
        static uint64_t bloomHash(K const& key) { return (keyBits(key) * 0x9e3779b97f4a7c15ull) >> 40; }
        // false means the key is surely missing
        bool mayContain(K const& key) const { return bloom.test(bloomHash(key)); }

        // number of entries
        size_t size() const { return items.size(); }

        // removes every entry
        void clear() {
            items.clear();
            bloom.clear();
        }

        // first entry, for loops
        auto begin() { return items.begin(); }
        // end of the entries, for loops
        auto end() { return items.end(); }
        // first entry, for loops (const)
        auto begin() const { return items.begin(); }
        // end of the entries, for loops (const)
        auto end() const { return items.end(); }

        // first item not below key
        auto lower(K const& key) const {
            return std::lower_bound(items.begin(), items.end(), key, [](auto const& a, K const& b) { return a.first < b; });
        }

        // first entry with a key not below key (const)
        auto lower(K const& key) {
            return std::lower_bound(items.begin(), items.end(), key, [](auto const& a, K const& b) { return a.first < b; });
        }

        // value of key, nullptr if missing
        V const* find(K const& key) const {
            if (!mayContain(key)) return nullptr;
            auto it = lower(key);
            return (it != items.end() && it->first == key) ? &it->second : nullptr;
        }

        // value of key, nullptr if absent (const)
        V* find(K const& key) {
            if (!mayContain(key)) return nullptr;
            auto it = lower(key);
            return (it != items.end() && it->first == key) ? &it->second : nullptr;
        }

        // 1 if the key is in the map, 0 otherwise
        size_t count(K const& key) const { return find(key) ? 1 : 0; }

        // find for growing keys: gallops forward from the last position (hint)
        V* findHint(K const& key, size_t& hint) {
            size_t const n = items.size();
            if (n == 0) return nullptr;
            if (hint >= n || items[hint].first > key) hint = 0;
            size_t lo = hint;
            size_t step = 1;
            size_t hi = hint;
            while (hi < n && items[hi].first < key) {
                lo = hi;
                hi += step;
                step <<= 1;
            }
            if (hi > n) hi = n;
            auto it = std::lower_bound(items.begin() + static_cast<long>(lo), items.begin() + static_cast<long>(hi), key, [](auto const& a, K const& b) { return a.first < b; });
            hint = static_cast<size_t>(it - items.begin());
            return (it != items.end() && it->first == key) ? &it->second : nullptr;
        }

        // same as findHint but returns the index, size() if missing
        size_t indexHint(K const& key, size_t& hint) const {
            size_t const n = items.size();
            if (n == 0) return 0;
            if (hint >= n || items[hint].first > key) hint = 0;
            size_t lo = hint;
            size_t step = 1;
            size_t hi = hint;
            while (hi < n && items[hi].first < key) {
                lo = hi;
                hi += step;
                step <<= 1;
            }
            if (hi > n) hi = n;
            auto it = std::lower_bound(items.begin() + static_cast<long>(lo), items.begin() + static_cast<long>(hi), key, [](auto const& a, K const& b) { return a.first < b; });
            hint = static_cast<size_t>(it - items.begin());
            return (it != items.end() && it->first == key) ? hint : n;
        }

        // value of key, inserted with V{} if missing
        V& operator[](K const& key) {
            bloom.set(bloomHash(key));
            auto it = lower(key);
            if (it == items.end() || it->first != key) it = items.insert(it, std::make_pair(key, V{}));
            return it->second;
        }

        // the bloom bit stays set, it only means "maybe"
        void erase(K const& key) {
            auto it = lower(key);
            if (it != items.end() && it->first == key) items.erase(it);
        }
    };

    template <typename K, typename V, int CH = 32, int BW = 16>
    struct ChunkMap {
        using Item = std::pair<K, V>;

        struct HashSlot {
            std::atomic<uint64_t> v{0};
            HashSlot() = default;
            HashSlot(HashSlot const&) : v(0) {}
            HashSlot& operator=(HashSlot const&) {
                v.store(0, std::memory_order_relaxed);
                return *this;
            }
        };

        struct Chunk : RefHdr {
            Item e[CH];
            HashSlot hash;
            HashSlot keys;
            void assignClone(Chunk const& o) { *this = o; }
            void resetForCreate() {
                hash.v.store(0, std::memory_order_relaxed);
                keys.v.store(0, std::memory_order_relaxed);
            }
            void onRecycle() noexcept {
                if constexpr (!std::is_trivially_destructible_v<Item>) {
                    for (int i = 0; i < CH; ++i) e[i] = Item{};
                }
            }
            bool oversized() const noexcept { return false; }
        };

        std::vector<RefPtr<Chunk>> chunks;
        size_t n = 0;
        typename FlatMap<K, V, BW>::Bloom bloom;

        // number of entries
        size_t size() const { return n; }
        // true if the map has no entries
        bool empty() const { return n == 0; }
        // false means the key is surely missing
        bool mayContain(K const& key) const { return bloom.test(FlatMap<K, V, BW>::bloomHash(key)); }

        // removes every entry
        void clear() {
            chunks.clear();
            n = 0;
            bloom.clear();
        }

        // returns entry i
        Item const& at(size_t i) const { return chunks[i / CH]->e[i % CH]; }
        // returns the key of entry i
        K const& keyAt(size_t i) const { return chunks[i / CH]->e[i % CH].first; }
        // number of entries in chunk c
        size_t chunkCount(size_t c) const { return std::min<size_t>(CH, n - c * CH); }

        // returns chunk c, copying it first if it is shared
        Chunk& uniq(size_t c) {
            auto& ptr = chunks[c];
            if (ptr.use_count() > 1) ptr = RefPtr<Chunk>::clone(*ptr);
            ptr->hash.v.store(0, std::memory_order_relaxed);
            ptr->keys.v.store(0, std::memory_order_relaxed);
            return *ptr;
        }

        // returns the cached hash of chunk c, computing it if needed
        template <class F>
        uint64_t chunkHash(size_t c, F compute) const {
            auto& slot = chunks[c]->hash.v;
            uint64_t h = slot.load(std::memory_order_relaxed);
            if (h == 0) {
                h = compute(static_cast<Item const*>(chunks[c]->e), chunkCount(c)) | 1u;
                slot.store(h, std::memory_order_relaxed);
            }
            return h;
        }

        // returns the cached key hash of chunk c, computing it if needed
        template <class F>
        uint64_t chunkKeysHash(size_t c, F compute) const {
            auto& slot = chunks[c]->keys.v;
            uint64_t h = slot.load(std::memory_order_relaxed);
            if (h == 0) {
                h = compute(static_cast<Item const*>(chunks[c]->e), chunkCount(c)) | 1u;
                slot.store(h, std::memory_order_relaxed);
            }
            return h;
        }

        // returns entry i for writing
        Item& mut(size_t i) { return uniq(i / CH).e[i % CH]; }

        // finds the first index whose key is not below key
        size_t lowerIdx(K const& key) const {
            size_t lo = 0;
            size_t hi = chunks.size();
            while (lo < hi) {
                size_t const mid = (lo + hi) / 2;
                if (!(key < chunks[mid]->e[0].first)) lo = mid + 1;
                else hi = mid;
            }
            if (lo == 0) return 0;
            size_t const c = lo - 1;
            Item const* first = chunks[c]->e;
            Item const* last = first + chunkCount(c);
            Item const* it = std::lower_bound(first, last, key, [](Item const& a, K const& b) { return a.first < b; });
            return c * CH + static_cast<size_t>(it - first);
        }

        // finds the index of key
        size_t indexOf(K const& key) const {
            if (!mayContain(key)) return n;
            size_t const i = lowerIdx(key);
            return (i < n && keyAt(i) == key) ? i : n;
        }

        // value of key, nullptr if missing
        V const* find(K const& key) const {
            size_t const i = indexOf(key);
            return i < n ? &at(i).second : nullptr;
        }

        // finds the value of key for writing
        V* find(K const& key) {
            size_t const i = indexOf(key);
            return i < n ? &mut(i).second : nullptr;
        }

        // 1 if the key is in the map, 0 otherwise
        size_t count(K const& key) const { return indexOf(key) < n ? 1 : 0; }

        // finds the index of key starting from a hint
        size_t indexHint(K const& key, size_t& hint) const {
            if (n == 0) return 0;
            if (hint >= n || key < keyAt(hint)) hint = 0;
            size_t lo = hint;
            size_t step = 1;
            size_t hi = hint;
            while (hi < n && keyAt(hi) < key) {
                lo = hi;
                hi += step;
                step <<= 1;
            }
            if (hi > n) hi = n;
            while (lo < hi) {
                size_t const mid = (lo + hi) / 2;
                if (keyAt(mid) < key) lo = mid + 1;
                else hi = mid;
            }
            hint = lo;
            return (lo < n && keyAt(lo) == key) ? lo : n;
        }

        // finds the value of key for writing starting from a hint
        V* findHint(K const& key, size_t& hint) {
            size_t const i = indexHint(key, hint);
            return i < n ? &mut(i).second : nullptr;
        }

        // inserts an item at position p
        void insertAt(size_t p, Item const& item) {
            if (n % CH == 0) chunks.push_back(RefPtr<Chunk>::create());
            ++n;
            size_t const last = (n - 1) / CH;
            size_t const pc = p / CH;
            for (size_t c = last; c > pc; --c) {
                Chunk& chunk = uniq(c);
                size_t const cnt = chunkCount(c);
                for (size_t k = cnt - 1; k > 0; --k) chunk.e[k] = chunk.e[k - 1];
                chunk.e[0] = chunks[c - 1]->e[CH - 1];
            }
            Chunk& chunk = uniq(pc);
            size_t const off = p - pc * CH;
            size_t const cnt = chunkCount(pc);
            for (size_t k = cnt - 1; k > off; --k) chunk.e[k] = chunk.e[k - 1];
            chunk.e[off] = item;
        }

        // removes the entry at position p
        void eraseAt(size_t p) {
            size_t const last = (n - 1) / CH;
            for (size_t c = p / CH; c <= last; ++c) {
                Chunk& chunk = uniq(c);
                size_t const cnt = chunkCount(c);
                size_t const start = c == p / CH ? p - c * CH : 0;
                for (size_t k = start; k + 1 < cnt; ++k) chunk.e[k] = chunk.e[k + 1];
                if (c < last)
                    chunk.e[CH - 1] = chunks[c + 1]->e[0];
                else
                    chunk.e[cnt - 1] = Item{};
            }
            --n;
            if (n % CH == 0) chunks.pop_back();
        }

        // value of key, inserted with V{} if missing
        V& operator[](K const& key) {
            bloom.set(FlatMap<K, V, BW>::bloomHash(key));
            size_t const i = lowerIdx(key);
            if (i < n && keyAt(i) == key) return mut(i).second;
            insertAt(i, Item(key, V{}));
            return mut(i).second;
        }

        // removes key from the map
        void erase(K const& key) {
            size_t const i = indexOf(key);
            if (i < n) eraseAt(i);
        }

        // removes every entry matching pred
        template <class Pred>
        void eraseIf(Pred pred) {
            size_t first = 0;
            while (first < n && !pred(at(first))) ++first;
            if (first == n) return;
            std::vector<Item> kept;
            kept.reserve(n - first);
            for (size_t i = first; i < n; ++i)
                if (!pred(at(i))) kept.push_back(at(i));
            size_t const c0 = first / CH;
            std::vector<Item> tail(chunks[c0]->e, chunks[c0]->e + (first - c0 * CH));
            tail.insert(tail.end(), kept.begin(), kept.end());
            chunks.resize(c0);
            n = c0 * CH;
            for (Item const& item : tail) {
                if (n % CH == 0) chunks.push_back(RefPtr<Chunk>::create());
                chunks.back()->e[n % CH] = item;
                ++n;
            }
        }

        struct ConstIter {
            ChunkMap const* m;
            size_t i;
            Item const& operator*() const { return m->at(i); }
            Item const* operator->() const { return &m->at(i); }
            ConstIter& operator++() {
                ++i;
                return *this;
            }
            bool operator!=(ConstIter const& o) const { return i != o.i; }
            bool operator==(ConstIter const& o) const { return i == o.i; }
        };
        ConstIter begin() const { return {this, 0}; }
        ConstIter end() const { return {this, n}; }

        struct View {
            ChunkMap const* m;
            Item const& operator[](size_t i) const { return m->at(i); }
            size_t size() const { return m->n; }
            ConstIter begin() const { return m->begin(); }
            ConstIter end() const { return m->end(); }
        };
        View view() const { return View{this}; }
    };

    template <typename K>
    struct FlatSet {
        std::vector<K> items;

        // number of keys
        size_t size() const { return items.size(); }
        // removes every key
        void clear() { items.clear(); }

        // 1 if the key is in the set, 0 otherwise
        size_t count(K const& key) const {
            auto it = std::lower_bound(items.begin(), items.end(), key);
            return (it != items.end() && *it == key) ? 1 : 0;
        }

        // adds the key, keeps the set sorted
        void insert(K const& key) {
            auto it = std::lower_bound(items.begin(), items.end(), key);
            if (it == items.end() || *it != key) items.insert(it, key);
        }

        // removes the key if present
        void erase(K const& key) {
            auto it = std::lower_bound(items.begin(), items.end(), key);
            if (it != items.end() && *it == key) items.erase(it);
        }
    };

    // FlatSet<std::pair<int, int>> with an O(1) order-independent XOR content hash matching search_maps.cpp.
    struct PairFlatSet : FlatSet<std::pair<int, int>> {
        mutable uint64_t hashVal = 0;
        mutable bool hashDirty = false;

        static uint64_t entryHash(std::pair<int, int> const& id) noexcept {
            uint64_t const pair = (static_cast<uint64_t>(static_cast<uint32_t>(id.first)) << 32) |
                                  static_cast<uint32_t>(id.second);
            return pair * 0xbf58476d1ce4e5b9ull;
        }

        void clear() {
            items.clear();
            hashVal = 0;
            hashDirty = false;
        }

        void insert(std::pair<int, int> const& key) {
            auto it = std::lower_bound(items.begin(), items.end(), key);
            if (it == items.end() || *it != key) {
                items.insert(it, key);
                if (!hashDirty) hashVal ^= entryHash(key);
            }
        }

        void erase(std::pair<int, int> const& key) {
            auto it = std::lower_bound(items.begin(), items.end(), key);
            if (it != items.end() && *it == key) {
                items.erase(it);
                if (!hashDirty) hashVal ^= entryHash(key);
            }
        }

        void invalidateHash() noexcept { hashDirty = true; }

        uint64_t hash() const noexcept {
            if (hashDirty) {
                uint64_t h = 0;
                for (auto const& id : items) h ^= entryHash(id);
                hashVal = h;
                hashDirty = false;
            }
            return hashVal;
        }
    };

}
