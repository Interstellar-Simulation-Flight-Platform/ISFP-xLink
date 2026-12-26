#ifndef CONFIG_MANAGER_H
#define CONFIG_MANAGER_H

// ConfigManager (src/config_manager.cpp): schema-driven Settings.json

#include "isfp_base.h"

namespace ISFP {
    // ==================== Schema-Driven ConfigManager ====================
    // All settings are defined in a single schema table (RegisterDefaults) with:
    //   - key: dot-notation path, e.g. "window.position.x"
    //   - default: typed default value
    //   - description: human-readable documentation
    //   - section: group name for logical organization
    //
    // JSON output follows a clean, hierarchical config format:
    //   {
    //       "meta": { "version": 1, ... },
    //       "window": { "position": { "x": 50, "y": 50 }, ... },
    //       "ui": { "language": "EN", "scale": 1.0, ... },
    //       ...
    //   }
    //
    // To add a new setting: just add one Register() call in RegisterDefaults().
    struct ConfigSchemaEntry {
        const char* key;            // dot-notation path, e.g. "window.position.x"
        json        default_value;  // typed default
        const char* description;    // human-readable description
        const char* section;        // group name (window, ui, plugin, hotkey, meta)
    };

    class ConfigManager {
    public:
        ConfigManager();
        ~ConfigManager();

        // Register all known settings with defaults (called once after construction)
        void RegisterDefaults();

        // Load from Settings.json, then ApplyDefaults() for any missing keys
        bool Load();
        // Save entire data_ to Settings.json with clean formatting
        bool Save();

        // --- Typed getters (read from data_, fallback to default if not found) ---
        int         GetInt(const std::string& key, int default_val = 0) const;
        float       GetFloat(const std::string& key, float default_val = 0.0f) const;
        bool        GetBool(const std::string& key, bool default_val = false) const;
        std::string GetString(const std::string& key, const std::string& default_val = "") const;

        // --- Typed setters (write into data_) ---
        void SetInt(const std::string& key, int val);
        void SetFloat(const std::string& key, float val);
        void SetBool(const std::string& key, bool val);
        void SetString(const std::string& key, const std::string& val);

        // Key existence check
        bool HasKey(const std::string& key) const;
        void RemoveKey(const std::string& key);

        // Access all registered schema entries (for introspection / migration)
        const std::vector<ConfigSchemaEntry>& GetSchema() const { return schema_; }

    private:
        json data_;
        std::string file_path_;
        std::vector<ConfigSchemaEntry> schema_;

        // Fill in any missing keys from their registered defaults
        void ApplyDefaults();

        // Register a single schema entry
        void Register(
            const char* key,
            json default_value,
            const char* description,
            const char* section);

        // Navigate dot-notation path to parent node, extract leaf key name
        json*       ResolvePtr(std::string& out_leaf, const std::string& key, bool create);
        const json* ResolvePtr(std::string& out_leaf, const std::string& key) const;
    };

    extern ConfigManager* g_config;

} // namespace ISFP

#endif // CONFIG_MANAGER_H
