remap_plugin_query
==================

`remap_plugin_query` is a plugin enabling seamless spatial and symbolic spatial querying in `reMap`.

By enabling a `PluginQuery`, `reMap` starts exposing a querying interface, available via the service `remap/query`.
This interface allows you to query the current spatial and symbolic state of the map via SPARQL queries. The interface takes inspiration from the ROS interfaces exposed by [`knowledge_core`](https://github.com/severin-lemaignan/knowledge_core). The plugin extends the `knowledge_core` ROS `query` interface by adding functionalities to associate spatial information to the symbolic query results.

In future work, we plan to extend the plugin to support different query types.

## Installation

To install the plugin, clone the directory in your `reMap` workspace.

```bash
